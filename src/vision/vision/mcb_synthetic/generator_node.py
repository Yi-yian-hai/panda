"""ROS orchestration for Gazebo-truth MCB synthetic samples.

Geometry, sampling, synchronization, labels, file output, and destructive
entity policy remain in their focused modules. This module never controls a
robot, gripper, MoveIt, or Gazebo attachment service.
"""

from io import BytesIO
import math
import os
import random
from pathlib import Path
import threading
import time

from vision.workpiece_profile import (
    load_workpiece_catalog, profile_geometry_metadata, profile_identity_metadata)

from .augmentation import (
    AugmentationConfig,
    apply_augmentation,
    augmentation_to_metadata,
    sample_augmentation,
)
from .distractors import (
    build_box_sdf,
    load_industrial_whitelist,
    sample_generated_box,
    select_industrial_model,
)
from .capture import RosSynchronizedCapture, stamp_seconds
from .dataset_writer import DatasetWriter, SamplePayload, ensure_json_finite
from .gazebo_client import (
    DATASET_OCCLUDER_PREFIX,
    DATASET_TARGET_ENTITY,
    GazeboDatasetClient,
    require_dataset_entity_name,
)
from .labels import serialize_yolo_obb
from .model_geometry import load_box_geometry
from .projection import project_model_geometry
from .planning import build_trial_plans, plan_for_index
from .sampling import (
    PoseModeConfig,
    PoseSamplingConfig,
    plane_safe_origin_z,
    sample_pose_mode,
)
from .randomization import (
    estimate_dataset_storage,
    occluder_box_sdf,
    sample_extreme_occluders,
    sample_scene_randomization,
    validate_requested_sample_count,
)
from .visibility import (
    depth_array_to_metres,
    measure_depth_visibility,
    validate_extreme_occlusion,
)

MATRIX80_WORKPIECE_ID = "dg_mcb_2p_dataset_static"


def load_matrix80_workpiece_profile(catalog_path):
    try:
        profile = load_workpiece_catalog(catalog_path).get(MATRIX80_WORKPIECE_ID)
        dimensions = profile.geometry.semantic_dimensions_m
        axes = profile.geometry.semantic_axis_mapping
        compatible = (
            profile.workpiece_id == MATRIX80_WORKPIECE_ID
            and profile.class_id == 0 and profile.class_name == "mcb" and profile.family == "mcb"
            and profile.profile_role == "simulation_surrogate"
            and profile.spec_resolver_eligible is False
            and profile.gazebo.model == MATRIX80_WORKPIECE_ID
            and profile.gazebo.collision == "main_collision"
            and (axes.length, axes.width, axes.height) == ("y", "x", "z")
            and all(math.isclose(a, b, abs_tol=1e-12) for a, b in
                    zip((dimensions.length, dimensions.width, dimensions.height), (.070, .036, .082))))
    except Exception as exc:
        raise GenerationError("MATRIX80_PROFILE_INCOMPATIBLE", str(exc)) from exc
    if not compatible:
        raise GenerationError("MATRIX80_PROFILE_INCOMPATIBLE")
    return profile
from .types import CameraModel, ScenePose, quaternion_matrix, rotate_point


class GenerationError(RuntimeError):
    """Expected safe sample rejection with a stable machine-readable reason."""

    def __init__(self, reason, detail=''):
        self.reason = str(reason)
        self.detail = str(detail)
        super().__init__(self.reason if not self.detail else '{0}: {1}'.format(self.reason, self.detail))


def response_status_detail(response):
    """Return optional Gazebo status text without assuming every service has it."""

    return str(getattr(response, 'status_message', '') or '')


def wait_for_entity_presence(query, expected_present, maximum_checks=50, pause=None):
    """Poll a GetEntityState-like query until Gazebo lifecycle state settles."""

    maximum_checks = int(maximum_checks)
    if maximum_checks < 1:
        raise ValueError('maximum_checks must be positive')
    last_response = None
    for check_index in range(maximum_checks):
        last_response = query()
        if bool(last_response.success) == bool(expected_present):
            return last_response
        if pause is not None and check_index + 1 < maximum_checks:
            pause()
    raise GenerationError(
        'ENTITY_STATE_TRANSITION_TIMEOUT',
        'expected_present={0}, last_detail={1}'.format(
            bool(expected_present), response_status_detail(last_response),
        ),
    )


def capture_scene_change_stamp(ros_clock):
    """Capture a scene-change stamp exclusively from a ROS clock object."""

    if not hasattr(ros_clock, 'now'):
        raise GenerationError('ROS_CLOCK_REQUIRED')
    try:
        stamp = ros_clock.now().to_msg()
        stamp_seconds(stamp)
    except (AttributeError, TypeError, ValueError) as exc:
        raise GenerationError('ROS_CLOCK_REQUIRED', str(exc)) from exc
    return stamp


def validate_preflight_snapshot(services, publishers, camera_info_available, tf_available):
    """Validate a complete middleware readiness snapshot before scene mutation."""

    service_reasons = (
        ('spawn', 'SPAWN_SERVICE_UNAVAILABLE'),
        ('delete', 'DELETE_SERVICE_UNAVAILABLE'),
        ('get_state', 'GET_STATE_SERVICE_UNAVAILABLE'),
        ('set_state', 'SET_STATE_SERVICE_UNAVAILABLE'),
    )
    for key, reason in service_reasons:
        if not bool(services.get(key, False)):
            raise GenerationError(reason)
    publisher_reasons = (
        ('rgb', 'RGB_TOPIC_UNAVAILABLE'),
        ('depth', 'DEPTH_TOPIC_UNAVAILABLE'),
        ('camera_info', 'CAMERA_INFO_TOPIC_UNAVAILABLE'),
    )
    for key, reason in publisher_reasons:
        if int(publishers.get(key, 0)) < 1:
            raise GenerationError(reason)
    if not camera_info_available:
        raise GenerationError('CAMERA_INFO_UNAVAILABLE')
    if not tf_available:
        raise GenerationError('TF_UNAVAILABLE')
    return True


def depth_message_to_npy(depth_message, depth_array):
    """Serialize the raw depth array without changing dtype or values."""

    try:
        import numpy as np
    except ImportError as exc:
        raise GenerationError('NUMPY_REQUIRED', str(exc)) from exc
    encoding = str(depth_message.encoding).upper()
    expected_dtype = {'16UC1': np.dtype('uint16'), '32FC1': np.dtype('float32')}.get(encoding)
    if expected_dtype is None:
        raise GenerationError('UNSUPPORTED_DEPTH_ENCODING', encoding)
    array = np.asarray(depth_array)
    if array.ndim != 2 or array.shape != (int(depth_message.height), int(depth_message.width)):
        raise GenerationError('DEPTH_SHAPE_MISMATCH')
    if array.dtype != expected_dtype:
        raise GenerationError(
            'DEPTH_DTYPE_MISMATCH',
            'encoding={0}, dtype={1}'.format(encoding, array.dtype),
        )
    stream = BytesIO()
    np.save(stream, array, allow_pickle=False)
    return stream.getvalue(), array.dtype.name, 0.001 if encoding == '16UC1' else 1.0


def validate_projection_for_sample(projection, require_full_inside, minimum_area_px):
    if bool(require_full_inside) and not projection.fully_inside_image:
        raise GenerationError('OBB_OUTSIDE_IMAGE')
    if not math.isfinite(float(projection.projected_area_px)):
        raise GenerationError('PROJECTED_AREA_INVALID')
    if projection.projected_area_px < float(minimum_area_px):
        raise GenerationError('PROJECTED_AREA_TOO_SMALL')
    return projection


def build_sample_metadata(
    *, identity, topics, synchronization, image, camera_info,
    world_to_camera, entity_pose_world, model_geometry, projection,
    ground_truth_measurement, ground_truth_axes_world,
    ground_truth_graspability, randomization=None, visibility=None,
    workpiece_profile=None,
):
    """Build schema-v2 metadata and reject NaN/Inf before file output."""

    metadata = {
        'schema_version': 2,
        **dict(identity),
        **dict(topics),
        **dict(synchronization),
        **dict(image),
        'camera_intrinsics': dict(camera_info),
        'world_to_camera': dict(world_to_camera),
        'entity_pose_world': dict(entity_pose_world),
        'model_geometry': dict(model_geometry),
        'projection': dict(projection),
        'ground_truth_measurement': dict(ground_truth_measurement),
        'ground_truth_axes_world': dict(ground_truth_axes_world),
        'ground_truth_graspability': dict(ground_truth_graspability),
        'randomization': dict(randomization or {}),
        'visibility': dict(visibility or {}),
        'label_source': 'gazebo_truth_projection',
    }
    if workpiece_profile is not None:
        metadata.update({
            'workpiece': profile_identity_metadata(workpiece_profile),
            'nominal_geometry': profile_geometry_metadata(workpiece_profile),
            'measurement_ground_truth': {
                'source': 'gazebo_truth',
                **dict(ground_truth_measurement),
                'true_pose_world': dict(entity_pose_world),
                'axes_world': dict(ground_truth_axes_world),
                'obb_projection': dict(projection),
            },
            'specification': dict(workpiece_profile.specification),
        })
    ensure_json_finite(metadata)
    return metadata


def _stamp_dict(stamp):
    return {'sec': int(stamp.sec), 'nanosec': int(stamp.nanosec)}


def _quaternion_tuple(quaternion):
    return (
        float(quaternion.x), float(quaternion.y),
        float(quaternion.z), float(quaternion.w),
    )


def _position_tuple(position):
    return (float(position.x), float(position.y), float(position.z))


def _rpy_from_quaternion(quaternion):
    x, y, z, w = (float(value) for value in quaternion)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch_term = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(pitch_term)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def _transform_matrix(transform):
    quaternion = _quaternion_tuple(transform.rotation)
    rotation = quaternion_matrix(quaternion)
    translation = _position_tuple(transform.translation)
    return tuple(
        tuple(rotation[row][column] for column in range(3)) + (translation[row],)
        for row in range(3)
    ) + ((0.0, 0.0, 0.0, 1.0),)


def _projection_metadata(projection):
    return {
        'corners_8_px': [list(point) for point in projection.corners_pixel],
        'convex_hull_px': [list(point) for point in projection.convex_hull_pixel],
        'obb_corners_px': [list(point) for point in projection.obb_corners_pixel],
        'obb_corners_normalized': [list(point) for point in projection.obb_corners_normalized],
        'center_px': list(projection.center_pixel),
        'long_side_px': projection.long_side_px,
        'short_side_px': projection.short_side_px,
        'angle_rad': projection.angle_rad,
        'projected_area_px': projection.projected_area_px,
        'fully_inside_image': projection.fully_inside_image,
    }


def _service_call(client, request, timeout_sec):
    """Wait on a service future; monotonic time is only a timeout domain."""

    future = client.call_async(request)
    completed = threading.Event()
    future.add_done_callback(lambda unused: completed.set())
    if not completed.wait(float(timeout_sec)):
        raise GenerationError('GAZEBO_SERVICE_TIMEOUT')
    exception = future.exception()
    if exception is not None:
        raise GenerationError('GAZEBO_SERVICE_FAILED', str(exception))
    return future.result()


def attempt_seed(plan, attempt):
    retry = int(attempt)
    if retry < 0:
        raise ValueError("attempt must be nonnegative")
    return int(plan.scene_seed) + retry * 1000003


def camera_facing_plate_rpy(view_unit):
    """Return RPY whose local +Y plate normal faces the camera."""

    values = tuple(
        float(value)
        for value in view_unit
    )

    if (
        len(values) != 3
        or not all(
            math.isfinite(value)
            for value in values
        )
    ):
        raise ValueError(
            "view_unit must contain three finite values"
        )

    norm = math.sqrt(
        sum(value * value for value in values)
    )

    if norm <= 1e-12:
        raise ValueError(
            "view_unit must be non-zero"
        )

    unit_x, unit_y, unit_z = (
        value / norm
        for value in values
    )

    horizontal_norm = math.hypot(
        unit_x,
        unit_y,
    )

    if horizontal_norm <= 1e-12:
        yaw = 0.0
    else:
        # Local +Y is the thin-axis normal of the plate.
        yaw = math.atan2(
            -unit_x,
            unit_y,
        )

    roll = math.asin(
        max(
            -1.0,
            min(1.0, unit_z),
        )
    )

    return roll, 0.0, yaw



def sample_handler_name(plan):
    if (
        plan.sample_kind == "positive"
        and plan.pose_mode in (
            "upright",
            "sideways",
            "inverted",
        )
        and plan.negative_kind is None
    ):
        return "positive"

    if (
        plan.sample_kind == "hard_negative"
        and plan.pose_mode is None
        and plan.negative_kind in (
            "empty_scene",
            "industrial_clutter",
            "similar_object",
            "extreme_occlusion",
        )
    ):
        return plan.negative_kind

    raise GenerationError(
        "INVALID_SAMPLE_PLAN",
        repr(plan),
    )


def build_v3_identity(plan, attempt):
    return {
        "sample_id": plan.sample_id,
        "split": plan.split,
        "sample_kind": plan.sample_kind,
        "pose_mode": plan.pose_mode,
        "negative_kind": plan.negative_kind,
        "similar_object_source": plan.similar_object_source,
        "model_slot": plan.model_slot,
        "plan_seed": int(plan.plan_seed),
        "attempt_seed": attempt_seed(plan, attempt),
        "augmentation_seed": int(plan.augmentation_seed),
        "scene_group_id": "scene-{0:06d}".format(
            int(plan.sample_index)
        ),
    }

DEFAULT_REQUIRED_SCENE_ENTITIES = (
    "dg_transfer_conveyor_infeed",
    "dg_transfer_conveyor_buffer",
    "dg_transfer_conveyor_outfeed",
    "dg_shared_assembly_station",
    "dg_robot3_overhead_rgbd_camera",
)


def validate_required_scene_entities(
    required_entities,
    query,
):
    # Fail closed unless every required baseline entity exists.
    names = tuple(
        str(name).strip()
        for name in required_entities
        if str(name).strip()
    )
    if not names:
        raise GenerationError(
            "REQUIRED_SCENE_ENTITIES_EMPTY"
        )

    missing = []
    for name in names:
        response = query(name)
        if not bool(getattr(response, "success", False)):
            missing.append(name)

    if missing:
        raise GenerationError(
            "SCENE_INCOMPLETE",
            ",".join(missing),
        )

    return names


def wait_for_transform(
    lookup,
    timeout_sec,
    retryable_exceptions,
    pause_sec=0.02,
    monotonic_fn=time.monotonic,
    sleep_fn=time.sleep,
):
    # Retry while TransformListener fills this process-local TF buffer.
    timeout = float(timeout_sec)
    pause = float(pause_sec)

    if timeout <= 0.0:
        raise ValueError("timeout_sec must be positive")
    if pause <= 0.0:
        raise ValueError("pause_sec must be positive")

    deadline = monotonic_fn() + timeout
    last_exception = None

    while True:
        try:
            return lookup()
        except retryable_exceptions as exc:
            last_exception = exc

        remaining = deadline - monotonic_fn()
        if remaining <= 0.0:
            raise last_exception

        sleep_fn(min(pause, remaining))


def create_generator_node_class():
    """Create the ROS Node class lazily so pure tests do not require ROS."""

    try:
        import cv2
        from ament_index_python.packages import get_package_share_directory
        from cv_bridge import CvBridge
        from gazebo_msgs.msg import EntityState
        from gazebo_msgs.srv import DeleteEntity, GetEntityState, SetEntityState, SpawnEntity
        from geometry_msgs.msg import Pose
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import CameraInfo
        from tf2_ros import Buffer, TransformException, TransformListener
    except ImportError as exc:
        raise RuntimeError('ROS 2, Gazebo messages, cv_bridge, and OpenCV are required') from exc

    class McbSyntheticGeneratorNode(Node):
        """Generate finite Gazebo-truth samples without touching production entities."""

        def __init__(self):
            super().__init__('mcb_synthetic_generator')
            defaults = {
                'dataset_root': 'datasets/mcb_obb_synth_v1',
                'num_samples': 1,
                'start_index': 0,
                'random_seed': 20260805,
                'plan_profile': 'trial_800',
                'rgb_topic': '/robot3_vision/color/image_raw',
                'depth_topic': '/robot3_vision/depth/image_raw',
                'color_camera_info_topic': '/robot3_vision/color/camera_info',
                'camera_frame': 'robot3_vision_camera_optical_frame',
                'world_frame': 'world',
                'working_plane_z': 0.741,
                'plane_clearance_m': 0.001,
                'sync_queue_size': 10,
                'sync_slop_sec': 0.10,
                'discard_frames_after_scene_change': 3,
                'frame_wait_timeout_sec': 20.0,
                'service_wait_timeout_sec': 10.0,
                'required_scene_entities': list(DEFAULT_REQUIRED_SCENE_ENTITIES),
                'require_full_obb_inside_image': True,
                'minimum_projected_area_px': 400.0,
                'pickup_center_x': -1.11053,
                'pickup_center_y': -0.83199,
                'position_x_half_range_m': 0.08,
                'position_y_half_range_m': 0.12,
                'yaw_min_deg': -180.0,
                'yaw_max_deg': 180.0,
                'roll_min_deg': -12.0,
                'roll_max_deg': 12.0,
                'pitch_min_deg': -12.0,
                'pitch_max_deg': 12.0,
                'train_ratio': 0.80,
                'val_ratio': 0.10,
                'test_ratio': 0.10,
                'upright_tilt_deg': 12.0,
                'sideways_jitter_deg': 6.0,
                'inverted_jitter_deg': 6.0,
                'opening_safety_margin_m': 0.005,
                'gripper_max_opening_m': 0.085,
                'maximum_sample_retries': 10,
                'resume': False,
                'lighting_randomization_enabled': True,
                'occlusion_randomization_enabled': True,
                'rgb_augmentation_enabled': True,
                'maximum_occluders': 2,
                'industrial_model_whitelist':
                    'src/vision/config/'
                    'mcb_industrial_model_whitelist.yaml',
                'extreme_minimum_occluders': 2,
                'extreme_maximum_occluders': 3,
                'extreme_minimum_geometric_coverage': 0.90,
                'extreme_maximum_geometric_coverage': 0.98,
                'extreme_minimum_valid_depth_fraction': 0.60,
                'extreme_maximum_visible_fraction': 0.15,
                'extreme_depth_tolerance_m': 0.008,
                'extreme_mask_erosion_pixels': 1,
            }
            for name, value in defaults.items():
                self.declare_parameter(name, value)
            self._bridge = CvBridge()
            self._camera_info = None
            info_topic = self._string('color_camera_info_topic')
            self._info_subscription = self.create_subscription(
                CameraInfo, info_topic, self._camera_info_callback, 10,
            )
            self._capture = RosSynchronizedCapture(
                self, self._string('rgb_topic'), self._string('depth_topic'),
                self._integer('sync_queue_size'), self._number('sync_slop_sec'),
                self._integer('discard_frames_after_scene_change'),
            )
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._spawn = self.create_client(SpawnEntity, '/spawn_entity')
            self._delete = self.create_client(DeleteEntity, '/delete_entity')
            self._get_state = self.create_client(GetEntityState, '/get_entity_state')
            self._set_state = self.create_client(SetEntityState, '/set_entity_state')
            self._gazebo = GazeboDatasetClient(
                self._spawn, self._set_state, self._get_state, self._delete,
            )
            self._lighting_service_available = False

        def _string(self, name):
            return str(self.get_parameter(name).value)

        def _number(self, name):
            return float(self.get_parameter(name).value)

        def _integer(self, name):
            return int(self.get_parameter(name).value)

        def _camera_info_callback(self, message):
            if message.width > 0 and message.height > 0 and message.k[0] > 0.0 and message.k[4] > 0.0:
                self._camera_info = message

        def _lookup_transform(self):
            try:
                return wait_for_transform(
                    lambda: self._tf_buffer.lookup_transform(
                        self._string('camera_frame'),
                        self._string('world_frame'),
                        rclpy.time.Time(),
                    ),
                    self._number('service_wait_timeout_sec'),
                    (TransformException,),
                )
            except TransformException as exc:
                raise GenerationError('TF_UNAVAILABLE', str(exc)) from exc

        def _wait_for_camera_info(self, timeout_sec):
            deadline = time.monotonic() + float(timeout_sec)
            while self._camera_info is None and time.monotonic() < deadline:
                time.sleep(0.02)
            if self._camera_info is None:
                raise GenerationError('CAMERA_INFO_UNAVAILABLE')
            return self._camera_info

        def _preflight(self):
            timeout = self._number('service_wait_timeout_sec')
            clients = {
                'spawn': self._spawn,
                'delete': self._delete,
                'get_state': self._get_state,
                'set_state': self._set_state,
            }
            services = {name: client.wait_for_service(timeout_sec=timeout) for name, client in clients.items()}
            publishers = {
                'rgb': self.count_publishers(self._string('rgb_topic')),
                'depth': self.count_publishers(self._string('depth_topic')),
                'camera_info': self.count_publishers(self._string('color_camera_info_topic')),
            }
            camera_info = self._wait_for_camera_info(timeout)
            transform = self._lookup_transform()
            validate_preflight_snapshot(services, publishers, camera_info is not None, transform is not None)
            service_names = {name for name, unused_types in self.get_service_names_and_types()}
            lighting_service_detected = '/gazebo/set_light_properties' in service_names
            self._lighting_service_available = False
            if bool(self.get_parameter('lighting_randomization_enabled').value):
                self.get_logger().warning(
                    (
                        '灯光服务存在但未配置可恢复的基准状态；灯光随机化安全禁用'
                        if lighting_service_detected
                        else '未发现/gazebo/set_light_properties；灯光随机化禁用，其余生成继续'
                    )
                )
            return camera_info, transform

        def _delete_dataset_entity_if_present(self, entity_name):
            entity_name = require_dataset_entity_name(entity_name)
            response = self._query_entity(entity_name)
            if not response.success:
                return
            delete_request = DeleteEntity.Request()
            delete_request.name = entity_name
            deleted = _service_call(self._delete, delete_request, self._number('service_wait_timeout_sec'))
            if not deleted.success:
                raise GenerationError('EXISTING_DATASET_ENTITY_DELETE_FAILED', response_status_detail(deleted))
            wait_for_entity_presence(
                lambda: self._query_entity(entity_name), False,
                maximum_checks=50, pause=lambda: time.sleep(0.02),
            )

        def _query_entity(self, entity_name):
            entity_name = require_dataset_entity_name(entity_name)
            request = GetEntityState.Request()
            request.name = entity_name
            request.reference_frame = self._string('world_frame')
            return _service_call(self._get_state, request, self._number('service_wait_timeout_sec'))

        def _query_scene_entity(self, entity_name):
            entity_name = str(entity_name).strip()
            if not entity_name:
                raise GenerationError(
                    'SCENE_ENTITY_NAME_EMPTY'
                )
            request = GetEntityState.Request()
            request.name = entity_name
            request.reference_frame = self._string('world_frame')
            return _service_call(
                self._get_state,
                request,
                self._number('service_wait_timeout_sec'),
            )

        def _pose_message(self, scene_pose):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = scene_pose.position_world
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = scene_pose.quaternion_world
            return pose

        def _spawn_target(self, model_xml, scene_pose):
            self._delete_dataset_entity_if_present(DATASET_TARGET_ENTITY)
            request = SpawnEntity.Request()
            request.name = DATASET_TARGET_ENTITY
            request.xml = model_xml
            request.robot_namespace = ''
            request.initial_pose = self._pose_message(scene_pose)
            request.reference_frame = self._string('world_frame')
            response = _service_call(self._spawn, request, self._number('service_wait_timeout_sec'))
            if not response.success:
                raise GenerationError('SPAWN_FAILED', response_status_detail(response))
            self._gazebo.remember_spawned(DATASET_TARGET_ENTITY)
            wait_for_entity_presence(
                lambda: self._query_entity(DATASET_TARGET_ENTITY), True,
                maximum_checks=50, pause=lambda: time.sleep(0.02),
            )

        def _spawn_occluders(self, randomization, target_pose):
            for specification in randomization.occluders:
                self._delete_dataset_entity_if_present(specification.name)
                height = specification.size_m[2]
                pose = ScenePose.from_rpy(
                    (
                        target_pose.position_world[0] + specification.offset_xy_m[0],
                        target_pose.position_world[1] + specification.offset_xy_m[1],
                        self._number('working_plane_z') + self._number('plane_clearance_m') + height / 2.0,
                    ),
                    0.0, 0.0, specification.yaw_rad,
                )
                request = SpawnEntity.Request()
                request.name = specification.name
                request.xml = occluder_box_sdf(specification.size_m, specification.rgba)
                request.robot_namespace = ''
                request.initial_pose = self._pose_message(pose)
                request.reference_frame = self._string('world_frame')
                response = _service_call(self._spawn, request, self._number('service_wait_timeout_sec'))
                if not response.success:
                    raise GenerationError('OCCLUDER_SPAWN_FAILED', response_status_detail(response))
                self._gazebo.remember_spawned(specification.name)
                wait_for_entity_presence(
                    lambda name=specification.name: self._query_entity(name), True,
                    maximum_checks=50, pause=lambda: time.sleep(0.02),
                )

        def _set_target_pose(self, scene_pose):
            request = SetEntityState.Request()
            request.state = EntityState()
            request.state.name = DATASET_TARGET_ENTITY
            request.state.pose = self._pose_message(scene_pose)
            request.state.reference_frame = self._string('world_frame')
            response = _service_call(self._set_state, request, self._number('service_wait_timeout_sec'))
            if not response.success:
                raise GenerationError('SET_ENTITY_STATE_FAILED', response_status_detail(response))

        def _truth_pose(self):
            request = GetEntityState.Request()
            request.name = DATASET_TARGET_ENTITY
            request.reference_frame = self._string('world_frame')
            response = _service_call(self._get_state, request, self._number('service_wait_timeout_sec'))
            if not response.success:
                raise GenerationError('GET_ENTITY_STATE_FAILED', response_status_detail(response))
            return response.state.pose

        def _cleanup(self):
            for name in reversed(self._gazebo.cleanup_names()):
                request = DeleteEntity.Request()
                request.name = name
                try:
                    response = _service_call(self._delete, request, self._number('service_wait_timeout_sec'))
                    if response.success or not self._query_entity(name).success:
                        wait_for_entity_presence(
                            lambda entity_name=name: self._query_entity(entity_name), False,
                            maximum_checks=50, pause=lambda: time.sleep(0.02),
                        )
                        self._gazebo.forget_deleted(name)
                    else:
                        self.get_logger().error('数据集实体清理失败 %s: %s' % (name, response_status_detail(response)))
                except Exception as exc:
                    self.get_logger().error('数据集实体清理异常 %s: %s' % (name, exc))

        def _sampling_config(self):
            return PoseSamplingConfig(
                pickup_center_x=self._number('pickup_center_x'),
                pickup_center_y=self._number('pickup_center_y'),
                position_x_half_range_m=self._number('position_x_half_range_m'),
                position_y_half_range_m=self._number('position_y_half_range_m'),
                yaw_min_rad=math.radians(self._number('yaw_min_deg')),
                yaw_max_rad=math.radians(self._number('yaw_max_deg')),
                roll_min_rad=math.radians(self._number('roll_min_deg')),
                roll_max_rad=math.radians(self._number('roll_max_deg')),
                pitch_min_rad=math.radians(self._number('pitch_min_deg')),
                pitch_max_rad=math.radians(self._number('pitch_max_deg')),
            )

        def _encode_images(
            self,
            rgb_message,
            depth_message,
            projection=None,
            augmentation_plan=None,
            review_caption=None,
        ):
            import numpy as np

            rgb = self._bridge.imgmsg_to_cv2(
                rgb_message,
                desired_encoding="bgr8",
            )
            depth = self._bridge.imgmsg_to_cv2(
                depth_message,
                desired_encoding="passthrough",
            )

            source_rgb = np.asarray(rgb, dtype=np.uint8)
            if augmentation_plan is None:
                saved_rgb = source_rgb.copy()
            else:
                saved_rgb = apply_augmentation(
                    source_rgb,
                    augmentation_plan,
                )

            success, rgb_encoded = cv2.imencode(
                ".png",
                saved_rgb,
            )
            if not success:
                raise GenerationError(
                    "RGB_PNG_ENCODING_FAILED"
                )

            (
                depth_encoded,
                dtype_name,
                depth_scale,
            ) = depth_message_to_npy(
                depth_message,
                np.asarray(depth),
            )

            preview = saved_rgb.copy()
            if projection is not None:
                corners = np.asarray(
                    projection.obb_corners_pixel,
                    dtype=np.int32,
                ).reshape((-1, 1, 2))
                cv2.polylines(
                    preview,
                    [corners],
                    True,
                    (0, 255, 0),
                    2,
                )
                center = tuple(
                    int(round(value))
                    for value in projection.center_pixel
                )
                cv2.circle(
                    preview,
                    center,
                    5,
                    (0, 0, 255),
                    -1,
                )
                long_end = (
                    int(
                        round(
                            center[0]
                            + math.cos(
                                projection.angle_rad
                            )
                            * projection.long_side_px
                            * 0.5
                        )
                    ),
                    int(
                        round(
                            center[1]
                            + math.sin(
                                projection.angle_rad
                            )
                            * projection.long_side_px
                            * 0.5
                        )
                    ),
                )
                short_end = (
                    int(
                        round(
                            center[0]
                            - math.sin(
                                projection.angle_rad
                            )
                            * projection.short_side_px
                            * 0.5
                        )
                    ),
                    int(
                        round(
                            center[1]
                            + math.cos(
                                projection.angle_rad
                            )
                            * projection.short_side_px
                            * 0.5
                        )
                    ),
                )
                cv2.line(
                    preview,
                    center,
                    long_end,
                    (255, 255, 0),
                    2,
                )
                cv2.line(
                    preview,
                    center,
                    short_end,
                    (0, 255, 255),
                    2,
                )

            if review_caption:
                cv2.putText(
                    preview,
                    str(review_caption),
                    (12, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )

            success, preview_encoded = cv2.imencode(
                ".png",
                preview,
            )
            if not success:
                raise GenerationError(
                    "PREVIEW_PNG_ENCODING_FAILED"
                )

            return (
                rgb_encoded.tobytes(),
                depth_encoded,
                preview_encoded.tobytes(),
                dtype_name,
                depth_scale,
            )

        def _make_positive_sample(
            self, plan, attempt, geometry, model_xml, writer, workpiece_profile,
        ):
            seed = attempt_seed(plan, attempt)
            sampled = sample_pose_mode(
                self._sampling_config(),
                PoseModeConfig(),
                plan.pose_mode,
                seed,
            )
            randomization = sample_scene_randomization(
                seed,
                bool(self.get_parameter('lighting_randomization_enabled').value),
                bool(self.get_parameter('occlusion_randomization_enabled').value),
                self._integer('maximum_occluders'),
            )
            origin_z = plane_safe_origin_z(
                geometry.local_corners_8, sampled.quaternion_world,
                self._number('working_plane_z'), self._number('plane_clearance_m'),
            )
            pose = ScenePose.from_rpy(
                (sampled.position_world[0], sampled.position_world[1], origin_z),
                sampled.roll_rad, sampled.pitch_rad, sampled.yaw_rad,
            )
            self._spawn_target(model_xml, pose)
            self._set_target_pose(pose)
            self._spawn_occluders(randomization, pose)
            scene_stamp = capture_scene_change_stamp(self.get_clock())
            self._capture.scene_changed(scene_stamp)
            rgb_message, depth_message = self._capture.wait(self._number('frame_wait_timeout_sec'))
            camera_info = self._camera_info
            transform_stamped = self._lookup_transform()
            truth_pose = self._truth_pose()
            truth_position = _position_tuple(truth_pose.position)
            truth_quaternion = _quaternion_tuple(truth_pose.orientation)
            truth_rpy = _rpy_from_quaternion(truth_quaternion)
            truth_scene_pose = ScenePose(truth_position, truth_quaternion, *truth_rpy)
            camera = CameraModel(
                int(camera_info.width), int(camera_info.height),
                float(camera_info.k[0]), float(camera_info.k[4]),
                float(camera_info.k[2]), float(camera_info.k[5]),
                camera_info.distortion_model, self._string('camera_frame'),
            )
            projection = project_model_geometry(
                geometry, truth_scene_pose,
                _transform_matrix(transform_stamped.transform), camera,
            )
            validate_projection_for_sample(
                projection,
                bool(self.get_parameter('require_full_obb_inside_image').value),
                self._number('minimum_projected_area_px'),
            )
            label = serialize_yolo_obb(workpiece_profile.class_id, projection.obb_corners_normalized)
            augmentation_plan = sample_augmentation(
                AugmentationConfig(),
                plan.augmentation_seed,
            )
            rgb_png, depth_npy, preview_png, depth_dtype, depth_scale = self._encode_images(
                rgb_message,
                depth_message,
                projection,
                augmentation_plan=augmentation_plan,
            )
            sample_id = plan.sample_id
            scene_group_id = "scene-{0:06d}".format(
                int(plan.sample_index)
            )
            split = plan.split
            center_offset = rotate_point(geometry.local_bbox_center_m, truth_quaternion)
            center_world = tuple(truth_position[i] + center_offset[i] for i in range(3))
            long_axis = rotate_point(geometry.long_axis_local, truth_quaternion)
            short_axis = rotate_point(geometry.short_axis_local, truth_quaternion)
            normal = rotate_point(geometry.surface_normal_local, truth_quaternion)
            horizontal = sorted((geometry.size_m[0], geometry.size_m[1]), reverse=True)
            safety = self._number('opening_safety_margin_m')
            maximum = self._number('gripper_max_opening_m')
            metadata = build_sample_metadata(
                identity={
                    **build_v3_identity(plan, attempt),
                    'seed': seed,
                },
                topics={
                    'rgb_topic': self._string('rgb_topic'),
                    'depth_topic': self._string('depth_topic'),
                    'camera_info_topic': self._string('color_camera_info_topic'),
                    'camera_frame': self._string('camera_frame'),
                    'world_frame': self._string('world_frame'),
                },
                synchronization={
                    'rgb_stamp': _stamp_dict(rgb_message.header.stamp),
                    'depth_stamp': _stamp_dict(depth_message.header.stamp),
                    'sync_delta_sec': abs(stamp_seconds(rgb_message.header.stamp) - stamp_seconds(depth_message.header.stamp)),
                },
                image={
                    'rgb_encoding': rgb_message.encoding,
                    'depth_encoding': depth_message.encoding,
                    'depth_dtype': depth_dtype,
                    'depth_scale': depth_scale,
                    'image_width': int(rgb_message.width),
                    'image_height': int(rgb_message.height),
                },
                camera_info={
                    'fx': camera.fx, 'fy': camera.fy, 'cx': camera.cx, 'cy': camera.cy,
                    'k': list(camera_info.k), 'p': list(camera_info.p), 'd': list(camera_info.d),
                    'distortion_model': camera_info.distortion_model,
                },
                world_to_camera={
                    'translation': list(_position_tuple(transform_stamped.transform.translation)),
                    'quaternion_xyzw': list(_quaternion_tuple(transform_stamped.transform.rotation)),
                },
                entity_pose_world={
                    'position': list(truth_position), 'quaternion_xyzw': list(truth_quaternion),
                    'roll_rad': truth_rpy[0], 'pitch_rad': truth_rpy[1], 'yaw_rad': truth_rpy[2],
                },
                model_geometry={
                    'local_bbox_center_m': list(geometry.local_bbox_center_m),
                    'size_m': list(geometry.size_m),
                    'local_corners_8': [list(point) for point in geometry.local_corners_8],
                },
                projection=_projection_metadata(projection),
                ground_truth_measurement={
                    'center_world_m': list(center_world), 'length_m': horizontal[0],
                    'width_m': horizontal[1], 'height_m': geometry.size_m[2],
                    'distance_camera_m': projection.distance_camera_m,
                },
                ground_truth_axes_world={
                    'long_axis': list(long_axis), 'short_axis': list(short_axis),
                    'surface_normal': list(normal),
                },
                ground_truth_graspability={
                    'short_side_required_width_m': horizontal[1] + 2.0 * safety,
                    'long_side_required_width_m': horizontal[0] + 2.0 * safety,
                    'short_side_geometrically_graspable': horizontal[1] + 2.0 * safety <= maximum,
                    'long_side_geometrically_graspable': horizontal[0] + 2.0 * safety <= maximum,
                },
                workpiece_profile=workpiece_profile,
                randomization={
                    'rgb_augmentation':
                        augmentation_to_metadata(
                            augmentation_plan
                        ),
                    'lighting': (
                        randomization.lighting
                        if self._lighting_service_available
                        else {
                            'enabled': False,
                            'disabled_reason': (
                                'CONFIG_DISABLED'
                                if not bool(self.get_parameter('lighting_randomization_enabled').value)
                                else (
                                    'BASELINE_RESTORE_UNCONFIGURED'
                                    if '/gazebo/set_light_properties' in {
                                        name for name, unused_types in self.get_service_names_and_types()
                                    }
                                    else 'SERVICE_UNAVAILABLE'
                                )
                            ),
                        }
                    ),
                    'occluders': [
                        {
                            'name': item.name,
                            'size_m': list(item.size_m),
                            'offset_xy_m': list(item.offset_xy_m),
                            'yaw_rad': item.yaw_rad,
                            'rgba': list(item.rgba),
                        }
                        for item in randomization.occluders
                    ],
                    'pose_ranges': {
                        'yaw_deg': [self._number('yaw_min_deg'), self._number('yaw_max_deg')],
                        'roll_deg': [self._number('roll_min_deg'), self._number('roll_max_deg')],
                        'pitch_deg': [self._number('pitch_min_deg'), self._number('pitch_max_deg')],
                    },
                },
                visibility={
                    'estimated_visible_fraction': 1.0 if not randomization.occluders else None,
                    'occlusion_mode': randomization.occlusion_mode,
                    'estimate_quality': 'exact_no_occluder' if not randomization.occluders else 'not_computed',
                },
            )
            paths = writer.write_sample(SamplePayload(
                sample_id,
                split,
                seed,
                scene_group_id,
                rgb_png,
                depth_npy,
                label,
                metadata,
                preview_png,
                sample_kind=plan.sample_kind,
                pose_mode=plan.pose_mode,
                negative_kind=plan.negative_kind,
            ))
            self.get_logger().info('已生成样本 %s (%s): %s' % (sample_id, split, paths['metadata']))
            return paths

        def _spawn_dataset_entity(
            self,
            entity_name,
            model_xml,
            scene_pose,
            failure_reason,
        ):
            """Spawn one dataset-owned entity through the safe whitelist."""

            name = require_dataset_entity_name(entity_name)
            self._delete_dataset_entity_if_present(name)

            request = SpawnEntity.Request()
            request.name = name
            request.xml = str(model_xml)
            request.robot_namespace = ""
            request.initial_pose = self._pose_message(scene_pose)
            request.reference_frame = self._string("world_frame")

            response = _service_call(
                self._spawn,
                request,
                self._number("service_wait_timeout_sec"),
            )
            if not response.success:
                raise GenerationError(
                    failure_reason,
                    response_status_detail(response),
                )

            self._gazebo.remember_spawned(name)
            wait_for_entity_presence(
                lambda: self._query_entity(name),
                True,
                maximum_checks=50,
                pause=lambda: time.sleep(0.02),
            )

        def _capture_negative_sample(
            self,
            plan,
            attempt,
            writer,
            scene_details,
            captured_pair=None,
            visibility_details=None,
        ):
            # Capture or reuse one hard-negative frame pair.
            if captured_pair is None:
                scene_stamp = capture_scene_change_stamp(
                    self.get_clock()
                )
                self._capture.scene_changed(scene_stamp)
                (
                    rgb_message,
                    depth_message,
                ) = self._capture.wait(
                    self._number("frame_wait_timeout_sec")
                )
            else:
                if len(captured_pair) != 2:
                    raise GenerationError(
                        "INVALID_CAPTURED_PAIR"
                    )
                rgb_message, depth_message = captured_pair

            augmentation_plan = sample_augmentation(
                AugmentationConfig(),
                plan.augmentation_seed,
            )
            (
                rgb_png,
                depth_npy,
                preview_png,
                depth_dtype,
                depth_scale,
            ) = self._encode_images(
                rgb_message,
                depth_message,
                projection=None,
                augmentation_plan=augmentation_plan,
                review_caption=(
                    "NEGATIVE: " + str(plan.negative_kind)
                ),
            )

            identity = {
                **build_v3_identity(plan, attempt),
                "seed": attempt_seed(plan, attempt),
            }
            if visibility_details is None:
                visibility_metadata = {
                    "occlusion_mode": plan.negative_kind,
                    "estimated_visible_fraction": None,
                    "estimate_quality":
                        "hard_negative_no_target",
                }
            else:
                visibility_metadata = dict(
                    visibility_details
                )

            metadata = {
                "schema_version": 2,
                **identity,
                "topics": {
                    "rgb_topic": self._string("rgb_topic"),
                    "depth_topic": self._string("depth_topic"),
                    "camera_info_topic": self._string(
                        "color_camera_info_topic"
                    ),
                    "camera_frame": self._string("camera_frame"),
                    "world_frame": self._string("world_frame"),
                },
                "synchronization": {
                    "rgb_stamp": _stamp_dict(
                        rgb_message.header.stamp
                    ),
                    "depth_stamp": _stamp_dict(
                        depth_message.header.stamp
                    ),
                    "sync_delta_sec": abs(
                        stamp_seconds(
                            rgb_message.header.stamp
                        )
                        - stamp_seconds(
                            depth_message.header.stamp
                        )
                    ),
                },
                "image": {
                    "rgb_encoding": rgb_message.encoding,
                    "depth_encoding": depth_message.encoding,
                    "depth_dtype": depth_dtype,
                    "depth_scale": depth_scale,
                    "image_width": int(rgb_message.width),
                    "image_height": int(rgb_message.height),
                },
                "randomization": {
                    "rgb_augmentation":
                        augmentation_to_metadata(
                            augmentation_plan
                        ),
                    "scene": scene_details,
                },
                "visibility": visibility_metadata,
            }
            ensure_json_finite(metadata)

            paths = writer.write_sample(
                SamplePayload(
                    sample_id=plan.sample_id,
                    split=plan.split,
                    seed=attempt_seed(plan, attempt),
                    scene_group_id=identity[
                        "scene_group_id"
                    ],
                    rgb_png=rgb_png,
                    depth_npy=depth_npy,
                    label_line="",
                    metadata=metadata,
                    preview_png=preview_png,
                    sample_kind="hard_negative",
                    pose_mode=None,
                    negative_kind=plan.negative_kind,
                )
            )
            self.get_logger().info(
                "已生成硬负样本 %s (%s): %s"
                % (
                    plan.sample_id,
                    plan.negative_kind,
                    paths["metadata"],
                )
            )
            return paths

        def _make_empty_scene_sample(
            self,
            plan,
            attempt,
            geometry,
            model_xml,
            writer,
        ):
            self._delete_dataset_entity_if_present(
                DATASET_TARGET_ENTITY
            )
            return self._capture_negative_sample(
                plan,
                attempt,
                writer,
                {
                    "handler": "empty_scene",
                    "entities": [],
                },
            )

        def _make_industrial_clutter_sample(
            self,
            plan,
            attempt,
            geometry,
            model_xml,
            writer,
        ):
            seed = attempt_seed(plan, attempt)
            randomizer = random.Random(seed)
            count = 1 + randomizer.randrange(3)
            entities = []

            for index in range(count):
                descriptor = sample_generated_box(
                    seed + index * 7919,
                    geometry.size_m,
                )
                name = DATASET_OCCLUDER_PREFIX + str(index)
                x = (
                    self._number("pickup_center_x")
                    + randomizer.uniform(-0.12, 0.12)
                )
                y = (
                    self._number("pickup_center_y")
                    + randomizer.uniform(-0.16, 0.16)
                )
                z = (
                    self._number("working_plane_z")
                    + self._number("plane_clearance_m")
                    + descriptor.size_m[2] / 2.0
                )
                pose = ScenePose.from_rpy(
                    (x, y, z),
                    0.0,
                    0.0,
                    randomizer.uniform(
                        -math.pi,
                        math.pi,
                    ),
                )
                self._spawn_dataset_entity(
                    name,
                    build_box_sdf(name, descriptor),
                    pose,
                    "CLUTTER_SPAWN_FAILED",
                )
                entities.append(
                    {
                        "name": name,
                        "family": descriptor.family,
                        "size_m": list(
                            descriptor.size_m
                        ),
                        "rgba": list(descriptor.rgba),
                    }
                )

            return self._capture_negative_sample(
                plan,
                attempt,
                writer,
                {
                    "handler": "industrial_clutter",
                    "entities": entities,
                },
            )

        def _make_similar_object_sample(
            self,
            plan,
            attempt,
            geometry,
            model_xml,
            writer,
        ):
            seed = attempt_seed(plan, attempt)
            randomizer = random.Random(seed)
            name = DATASET_OCCLUDER_PREFIX + "0"
            x = (
                self._number("pickup_center_x")
                + randomizer.uniform(-0.06, 0.06)
            )
            y = (
                self._number("pickup_center_y")
                + randomizer.uniform(-0.08, 0.08)
            )
            yaw = randomizer.uniform(-math.pi, math.pi)

            if plan.similar_object_source == "geometry":
                descriptor = sample_generated_box(
                    seed,
                    geometry.size_m,
                )
                z = (
                    self._number("working_plane_z")
                    + self._number("plane_clearance_m")
                    + descriptor.size_m[2] / 2.0
                )
                pose = ScenePose.from_rpy(
                    (x, y, z),
                    0.0,
                    0.0,
                    yaw,
                )
                model_source = build_box_sdf(
                    name,
                    descriptor,
                )
                scene_details = {
                    "handler": "similar_object",
                    "source": "geometry",
                    "family": descriptor.family,
                    "size_m": list(
                        descriptor.size_m
                    ),
                    "entity_name": name,
                }

            elif (
                plan.similar_object_source
                == "industrial_model"
            ):
                default_workspace = (
                    Path(__file__).resolve().parents[4]
                )
                configured_whitelist = Path(
                    self._string(
                        "industrial_model_whitelist"
                    )
                )
                config_path = (
                    configured_whitelist
                    if configured_whitelist.is_absolute()
                    else default_workspace
                    / configured_whitelist
                )
                asset_workspace = Path(
                    os.environ.get(
                        "MCB_V3_ASSET_WORKSPACE",
                        str(default_workspace),
                    )
                )
                models = load_industrial_whitelist(
                    config_path,
                    asset_workspace,
                )
                selected = select_industrial_model(
                    models,
                    plan.model_slot,
                    attempt,
                )
                model_source = (
                    selected.model_sdf.read_text(
                        encoding="utf-8"
                    )
                )
                pose = ScenePose.from_rpy(
                    (
                        x,
                        y,
                        self._number("working_plane_z")
                        + 0.05,
                    ),
                    0.0,
                    0.0,
                    yaw,
                )
                scene_details = {
                    "handler": "similar_object",
                    "source": "industrial_model",
                    "model_id": selected.model_id,
                    "model_sdf": str(
                        selected.model_sdf
                    ),
                    "entity_name": name,
                }

            else:
                raise GenerationError(
                    "INVALID_SIMILAR_OBJECT_SOURCE",
                    repr(plan.similar_object_source),
                )

            self._spawn_dataset_entity(
                name,
                model_source,
                pose,
                "SIMILAR_OBJECT_SPAWN_FAILED",
            )
            return self._capture_negative_sample(
                plan,
                attempt,
                writer,
                scene_details,
            )

        def _make_extreme_occlusion_sample(
            self,
            plan,
            attempt,
            geometry,
            model_xml,
            writer,
        ):
            # Baseline first, then save only a depth-confirmed occluded frame.
            import numpy as np

            seed = attempt_seed(plan, attempt)
            sampled = sample_pose_mode(
                self._sampling_config(),
                PoseModeConfig(),
                "upright",
                seed,
            )
            origin_z = plane_safe_origin_z(
                geometry.local_corners_8,
                sampled.quaternion_world,
                self._number("working_plane_z"),
                self._number("plane_clearance_m"),
            )
            pose = ScenePose.from_rpy(
                (
                    sampled.position_world[0],
                    sampled.position_world[1],
                    origin_z,
                ),
                sampled.roll_rad,
                sampled.pitch_rad,
                sampled.yaw_rad,
            )
            self._spawn_target(model_xml, pose)
            self._set_target_pose(pose)

            baseline_stamp = capture_scene_change_stamp(
                self.get_clock()
            )
            self._capture.scene_changed(baseline_stamp)
            (
                unused_baseline_rgb,
                baseline_depth_message,
            ) = self._capture.wait(
                self._number("frame_wait_timeout_sec")
            )

            camera_info = self._camera_info
            transform_stamped = self._lookup_transform()
            truth_pose = self._truth_pose()
            truth_position = _position_tuple(
                truth_pose.position
            )
            truth_quaternion = _quaternion_tuple(
                truth_pose.orientation
            )
            truth_rpy = _rpy_from_quaternion(
                truth_quaternion
            )
            truth_scene_pose = ScenePose(
                truth_position,
                truth_quaternion,
                *truth_rpy,
            )
            camera = CameraModel(
                int(camera_info.width),
                int(camera_info.height),
                float(camera_info.k[0]),
                float(camera_info.k[4]),
                float(camera_info.k[2]),
                float(camera_info.k[5]),
                camera_info.distortion_model,
                self._string("camera_frame"),
            )
            world_to_camera = _transform_matrix(
                transform_stamped.transform
            )
            projection = project_model_geometry(
                geometry,
                truth_scene_pose,
                world_to_camera,
                camera,
            )
            validate_projection_for_sample(
                projection,
                bool(
                    self.get_parameter(
                        "require_full_obb_inside_image"
                    ).value
                ),
                self._number(
                    "minimum_projected_area_px"
                ),
            )

            center_offset = rotate_point(
                geometry.local_bbox_center_m,
                truth_quaternion,
            )
            target_center = tuple(
                truth_position[index] + center_offset[index]
                for index in range(3)
            )
            rotation = tuple(
                tuple(
                    world_to_camera[row][column]
                    for column in range(3)
                )
                for row in range(3)
            )
            translation = tuple(
                world_to_camera[row][3]
                for row in range(3)
            )
            camera_world = tuple(
                -sum(
                    rotation[row][column]
                    * translation[row]
                    for row in range(3)
                )
                for column in range(3)
            )
            view_vector = tuple(
                camera_world[index] - target_center[index]
                for index in range(3)
            )
            view_distance = math.sqrt(
                sum(value * value for value in view_vector)
            )
            if (
                not math.isfinite(view_distance)
                or view_distance <= 0.05
            ):
                raise GenerationError(
                    "CAMERA_TARGET_GEOMETRY_INVALID"
                )
            view_unit = tuple(
                value / view_distance
                for value in view_vector
            )
            horizontal_norm = math.hypot(
                view_unit[0],
                view_unit[1],
            )
            if horizontal_norm <= 1e-6:
                raise GenerationError(
                    "CAMERA_VIEW_DIRECTION_INVALID"
                )
            right_unit = (
                -view_unit[1] / horizontal_norm,
                view_unit[0] / horizontal_norm,
                0.0,
            )
            (
                plate_roll,
                plate_pitch,
                plate_yaw,
            ) = camera_facing_plate_rpy(
                view_unit
            )

            baseline_depth_raw = (
                self._bridge.imgmsg_to_cv2(
                    baseline_depth_message,
                    desired_encoding="passthrough",
                )
            )
            try:
                baseline_depth_m = depth_array_to_metres(
                    np.asarray(baseline_depth_raw),
                    baseline_depth_message.encoding,
                )
                extreme = sample_extreme_occluders(
                    seed,
                    geometry.size_m,
                    minimum_count=self._integer(
                        "extreme_minimum_occluders"
                    ),
                    maximum_count=self._integer(
                        "extreme_maximum_occluders"
                    ),
                    minimum_coverage=self._number(
                        "extreme_minimum_geometric_coverage"
                    ),
                    maximum_coverage=self._number(
                        "extreme_maximum_geometric_coverage"
                    ),
                )
            except ValueError as exc:
                raise GenerationError(str(exc)) from exc

            entities = []
            front_offset_m = min(
                0.055,
                max(0.025, view_distance * 0.08),
            )
            for specification in extreme.occluders:
                lateral_m, vertical_m = (
                    specification.offset_xy_m
                )
                occluder_center = (
                    target_center[0]
                    + view_unit[0] * front_offset_m
                    + right_unit[0] * lateral_m,
                    target_center[1]
                    + view_unit[1] * front_offset_m
                    + right_unit[1] * lateral_m,
                    target_center[2]
                    + view_unit[2] * front_offset_m
                    + vertical_m,
                )
                occluder_pose = ScenePose.from_rpy(
                    occluder_center,
                    plate_roll,
                    plate_pitch,
                    plate_yaw + specification.yaw_rad,
                )
                self._spawn_dataset_entity(
                    specification.name,
                    occluder_box_sdf(
                        specification.size_m,
                        specification.rgba,
                    ),
                    occluder_pose,
                    "EXTREME_OCCLUDER_SPAWN_FAILED",
                )
                entities.append(
                    {
                        "name": specification.name,
                        "size_m": list(
                            specification.size_m
                        ),
                        "offset_lateral_m": lateral_m,
                        "offset_vertical_m": vertical_m,
                        "front_offset_m": front_offset_m,
                        "yaw_rad":
                            specification.yaw_rad,
                        "rgba": list(
                            specification.rgba
                        ),
                    }
                )

            occluded_stamp = capture_scene_change_stamp(
                self.get_clock()
            )
            self._capture.scene_changed(occluded_stamp)
            (
                occluded_rgb_message,
                occluded_depth_message,
            ) = self._capture.wait(
                self._number("frame_wait_timeout_sec")
            )
            occluded_depth_raw = (
                self._bridge.imgmsg_to_cv2(
                    occluded_depth_message,
                    desired_encoding="passthrough",
                )
            )
            try:
                occluded_depth_m = depth_array_to_metres(
                    np.asarray(occluded_depth_raw),
                    occluded_depth_message.encoding,
                )
                measured = measure_depth_visibility(
                    baseline_depth_m,
                    occluded_depth_m,
                    projection.convex_hull_pixel,
                    depth_tolerance_m=self._number(
                        "extreme_depth_tolerance_m"
                    ),
                    minimum_valid_fraction=self._number(
                        "extreme_minimum_valid_depth_fraction"
                    ),
                    erosion_pixels=self._integer(
                        "extreme_mask_erosion_pixels"
                    ),
                )
                validate_extreme_occlusion(
                    len(extreme.occluders),
                    extreme.geometric_coverage_fraction,
                    measured,
                    minimum_occluders=self._integer(
                        "extreme_minimum_occluders"
                    ),
                    minimum_geometric_coverage=self._number(
                        "extreme_minimum_geometric_coverage"
                    ),
                    maximum_visible_fraction=self._number(
                        "extreme_maximum_visible_fraction"
                    ),
                )
            except ValueError as exc:
                raise GenerationError(str(exc)) from exc

            scene_details = {
                "handler": "extreme_occlusion",
                "target_pose_world": {
                    "position": list(truth_position),
                    "quaternion_xyzw": list(
                        truth_quaternion
                    ),
                },
                "camera_position_world": list(
                    camera_world
                ),
                "entities": entities,
            }
            visibility_details = {
                "occlusion_mode":
                    "extreme_depth_confirmed",
                "occluder_count":
                    len(extreme.occluders),
                "geometric_coverage_fraction":
                    extreme.geometric_coverage_fraction,
                "valid_depth_fraction":
                    measured.valid_depth_fraction,
                "measured_visible_fraction":
                    measured.measured_visible_fraction,
                "depth_tolerance_m": self._number(
                    "extreme_depth_tolerance_m"
                ),
                "estimate_quality": "depth_confirmed",
            }
            return self._capture_negative_sample(
                plan,
                attempt,
                writer,
                scene_details,
                captured_pair=(
                    occluded_rgb_message,
                    occluded_depth_message,
                ),
                visibility_details=visibility_details,
            )

        def run(self):
            try:
                num_samples = validate_requested_sample_count(self._integer('num_samples'))
            except ValueError as exc:
                raise GenerationError('NUM_SAMPLES_OUT_OF_RANGE', str(exc)) from exc
            camera_info, unused_transform = self._preflight()
            plan_profile = self._string(
                "plan_profile"
            )
            if plan_profile != "trial_800":
                raise GenerationError(
                    "UNSUPPORTED_PLAN_PROFILE",
                    plan_profile,
                )
            plans = build_trial_plans(
                self._integer('random_seed')
            )
            workpiece_profile = load_matrix80_workpiece_profile(
                Path(get_package_share_directory('vision')) / 'config' / 'workpiece_catalog.yaml')
            for stale_name in (
                DATASET_TARGET_ENTITY,
                DATASET_OCCLUDER_PREFIX + '0',
                DATASET_OCCLUDER_PREFIX + '1',
                DATASET_OCCLUDER_PREFIX + '2',
            ):
                self._delete_dataset_entity_if_present(stale_name)
            model_path = (
                Path(get_package_share_directory('conveyor_belt_sim'))
                / 'models' / 'dg_mcb_2p_dataset_static' / 'model.sdf'
            )
            if not model_path.is_file():
                raise GenerationError('DATASET_MODEL_MISSING', str(model_path))
            model_xml = model_path.read_text(encoding='utf-8')
            geometry = load_box_geometry(model_path, 'main_collision')
            semantic = workpiece_profile.geometry.semantic_dimensions_m
            if not all(math.isclose(a, b, abs_tol=1e-12) for a, b in zip(
                    geometry.size_m, (semantic.width, semantic.length, semantic.height))):
                raise GenerationError('MATRIX80_PROFILE_INCOMPATIBLE', 'collision geometry mismatch')
            writer = DatasetWriter(self._string('dataset_root'))
            if bool(self.get_parameter('resume').value):
                for sample_id in writer.find_incomplete_samples():
                    moved = writer.quarantine_incomplete(sample_id)
                    self.get_logger().warning(
                        'resume隔离不完整样本 %s (%d files)' % (sample_id, len(moved))
                    )
            estimate = estimate_dataset_storage(
                num_samples, int(camera_info.width), int(camera_info.height), 4,
            )
            self.get_logger().info(
                '预计每张RGB %.2f MiB，Depth %.2f MiB，总计 %.2f MiB；'
                '运行时间按每张约2-20秒取决于Gazebo帧率' % (
                    estimate['rgb_bytes_per_sample'] / 1048576.0,
                    estimate['depth_bytes_per_sample'] / 1048576.0,
                    estimate['total_bytes'] / 1048576.0,
                )
            )
            outputs = []
            try:
                for offset in range(num_samples):
                    index = self._integer('start_index') + offset
                    plan = plan_for_index(plans, index)
                    sample_id = plan.sample_id
                    handler_name = sample_handler_name(plan)
                    handlers = {
                        "positive": lambda p, a, g, m, w: self._make_positive_sample(
                            p, a, g, m, w, workpiece_profile),
                        "empty_scene":
                            self._make_empty_scene_sample,
                        "industrial_clutter":
                            self._make_industrial_clutter_sample,
                        "similar_object":
                            self._make_similar_object_sample,
                        "extreme_occlusion":
                            self._make_extreme_occlusion_sample,
                    }
                    handler = handlers[handler_name]
                    if writer.is_committed(sample_id):
                        if bool(self.get_parameter('resume').value):
                            self.get_logger().info('resume跳过已提交样本 %s' % sample_id)
                            continue
                        raise GenerationError('SAMPLE_ALREADY_EXISTS', sample_id)
                    last_error = None
                    for attempt in range(1, self._integer('maximum_sample_retries') + 1):
                        try:
                            validate_required_scene_entities(
                                self.get_parameter(
                                    'required_scene_entities'
                                ).value,
                                self._query_scene_entity,
                            )
                            outputs.append(
                                handler(
                                    plan,
                                    attempt - 1,
                                    geometry,
                                    model_xml,
                                    writer,
                                )
                            )
                            last_error = None
                            break
                        except (GenerationError, TimeoutError) as exc:
                            last_error = exc
                            writer.record_rejection({
                                'sample_id': sample_id,
                                'seed': attempt_seed(plan, attempt - 1),
                                'plan_seed': int(plan.plan_seed),
                                'attempt_seed': attempt_seed(plan, attempt - 1),
                                'sample_kind': plan.sample_kind,
                                'pose_mode': plan.pose_mode,
                                'negative_kind': plan.negative_kind,
                                'attempt': attempt,
                                'reason': getattr(exc, 'reason', type(exc).__name__),
                                'detail': str(exc),
                                'ros_stamp': _stamp_dict(capture_scene_change_stamp(self.get_clock())),
                            })
                            self.get_logger().warning(
                                '样本 %s 第%d次尝试拒绝: %s' % (sample_id, attempt, exc)
                            )
                            if getattr(
                                exc,
                                'reason',
                                '',
                            ) == 'SCENE_INCOMPLETE':
                                raise
                        finally:
                            self._cleanup()
                    if last_error is not None:
                        raise GenerationError('MAXIMUM_SAMPLE_RETRIES_EXCEEDED', str(last_error))
            finally:
                self._cleanup()
            return outputs

    return McbSyntheticGeneratorNode


def shutdown_rclpy_if_ok(rclpy_module):
    """Best-effort shutdown that tolerates an already-closed ROS context."""
    try:
        if rclpy_module.ok():
            rclpy_module.shutdown()
    except Exception:
        return


def main(args=None):
    try:
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
    except ImportError as exc:
        raise RuntimeError('ROS 2 Humble rclpy is required for mcb_synthetic_generate') from exc
    rclpy.init(args=args)
    node = create_generator_node_class()()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    exit_code = 0
    try:
        node.run()
    except (GenerationError, TimeoutError, KeyboardInterrupt) as exc:
        node.get_logger().error(str(exc))
        exit_code = 1
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        shutdown_rclpy_if_ok(rclpy)
    if exit_code:
        raise SystemExit(exit_code)

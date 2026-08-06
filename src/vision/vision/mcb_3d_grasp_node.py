"""ROS 2 RGB-D measurement and geometric grasp-candidate publisher.

This node performs perception only.  It contains no action client, MoveIt
interface, Gazebo attach/lock client, arm command, or gripper command.

``grasp_candidate_metrics.data`` is flattened in PoseArray order with six
values per candidate: score, recommended_width_m, tilt_rad,
closing_axis_code (x=1, y=2), clearance_score, feasible (0/1).
"""

import math
import struct
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped
from geometry_msgs.msg import Vector3, Vector3Stamped
import rclpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Bool, Float32, Float32MultiArray, Header, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

try:
    from message_filters import ApproximateTimeSynchronizer, Subscriber
    from vision_msgs.msg import Detection2DArray
    STRICT_SYNC_AVAILABLE = True
except ImportError:
    ApproximateTimeSynchronizer = Subscriber = Detection2DArray = None
    STRICT_SYNC_AVAILABLE = False

from .mcb_3d_estimator import EstimatorConfig, estimate_visible_object
from .mcb_depth_geometry import (
    CameraIntrinsics,
    DetectionRegion,
    extract_camera_points,
    quaternion_to_rotation_matrix,
    transform_points,
)
from .mcb_grasp_analyzer import GripperConfig, analyze_grasp_feasibility
from .mcb_grasp_candidate_generator import (
    CandidateConfig,
    generate_grasp_candidates,
    select_recommended_candidate,
)
from .mcb_geometry import NormalizedRegion, detection_allowed_by_regions


class Mcb3DGraspNode(Node):
    """Synchronize perception inputs and publish measurements/candidates."""

    def __init__(self):
        super().__init__('mcb_3d_grasp_node')
        self._declare_parameters()
        self._validate_parameters()
        self.add_on_set_parameters_callback(
            self._reject_runtime_parameter_changes
        )
        self._bridge = CvBridge()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._world_frame = str(self.get_parameter('world_frame').value)
        self._camera_frame = str(self.get_parameter('camera_frame').value)
        self._max_age = float(self.get_parameter('max_detection_age_sec').value)
        self._sync_slop = float(self.get_parameter('sync_slop_sec').value)
        self._minimum_points = int(self.get_parameter('minimum_valid_points').value)
        self._color_info = None
        self._depth_info = None
        self._legacy_target = None
        self._legacy_valid = False
        self._legacy_received_ns = None
        self._last_depth_ns = None
        self._last_detection_ns = None
        self._last_reason = None
        self._last_was_valid = False
        self._startup_ns = self.get_clock().now().nanoseconds
        self._publish_debug_pointcloud = bool(
            self.get_parameter('publish_debug_pointcloud').value
        )
        self._publish_debug_markers = bool(
            self.get_parameter('publish_debug_markers').value
        )
        self._create_publishers()
        self._create_common_subscriptions()
        if STRICT_SYNC_AVAILABLE:
            self._create_strict_synchronizer()
            self.get_logger().info(
                '使用Detection2DArray+Depth ApproximateTimeSynchronizer严格模式'
            )
        else:
            self._create_legacy_subscriptions()
            self.get_logger().warning(
                'vision_msgs/message_filters不可用：使用无header的target_2d兼容模式；'
                '只校验本机接收年龄，不能声称RGB检测与Depth严格同步'
            )
        self.create_timer(0.1, self._watchdog)
        self.get_logger().info(
            'MCB三维测量/几何抓取候选节点已启动；不会控制机械臂或夹爪'
        )

    def _declare_parameters(self):
        defaults = {
            'detection_topic': '/vision/mcb/detection_2d',
            'legacy_target_topic': '/vision/mcb/target_2d',
            'legacy_valid_topic': '/vision/mcb/valid',
            'orientation_valid_topic': '/vision/mcb/orientation_valid',
            'depth_topic': '/robot3_vision/depth/image_raw',
            'color_camera_info_topic': '/robot3_vision/color/camera_info',
            'depth_camera_info_topic': '/robot3_vision/depth/camera_info',
            'camera_frame': 'robot3_vision_camera_optical_frame',
            'world_frame': 'world',
            'sync_queue_size': 10,
            'sync_slop_sec': 0.10,
            'max_detection_age_sec': 0.30,
            'tf_timeout_sec': 0.10,
            'min_depth_m': 0.10,
            'max_depth_m': 4.00,
            'depth_scale': 0.001,
            'minimum_valid_points': 100,
            'point_sampling_step': 2,
            'bbox_inner_margin_ratio': 0.10,
            'depth_mad_threshold': 3.5,
            'maximum_depth_std_m': 0.05,
            'minimum_axis_ratio': 1.15,
            'use_fixed_working_plane': True,
            'working_plane_z': 0.741,
            'minimum_object_height': 0.005,
            'maximum_object_height': 0.20,
            'minimum_detection_confidence': 0.50,
            'minimum_measurement_score': 0.60,
            'angled_grasp_enabled': True,
            'angled_grasp_tilts_deg': [20.0, 35.0],
            'maximum_tilt_deg': 45.0,
            'publish_debug_markers': True,
            'publish_debug_pointcloud': False,
            'pickup_roi.enabled': True,
            'pickup_roi.x_min': 0.0,
            'pickup_roi.y_min': 0.0,
            'pickup_roi.x_max': 1.0,
            'pickup_roi.y_max': 1.0,
            'assembly_roi.enabled': False,
            'assembly_roi.x_min': 0.0,
            'assembly_roi.y_min': 0.0,
            'assembly_roi.x_max': 1.0,
            'assembly_roi.y_max': 1.0,
            'context_region_scale': 1.8,
            'approach_clearance_radius_m': 0.025,
            'minimum_clearance_score': 0.20,
            'minimum_surface_normal_alignment': 0.70,
            'gripper.max_opening_m': 0.085,
            'gripper.min_opening_m': 0.0,
            'gripper.opening_safety_margin_m': 0.005,
            'gripper.finger_pad_length_m': 0.030,
            'gripper.minimum_contact_height_m': 0.015,
            'gripper.minimum_effective_width_m': 0.005,
            'gripper.long_side_safe': True,
            'gripper.closing_axis': 'x',
            'gripper.gripper_axis_offset_rad': 0.0,
            'gripper.grasp_center_offset_m': 0.0,
            'gripper.approach_clearance_m': 0.080,
            'gripper.pregrasp_distance_m': 0.120,
            'gripper.retreat_distance_m': 0.100,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.declare_parameter(
            'static_exclusion_regions',
            [],
            ParameterDescriptor(dynamic_typing=True),
        )

    def _validate_parameters(self):
        numeric_names = (
            'sync_queue_size', 'sync_slop_sec',
            'max_detection_age_sec', 'tf_timeout_sec',
            'min_depth_m', 'max_depth_m', 'depth_scale',
            'minimum_valid_points', 'point_sampling_step',
            'bbox_inner_margin_ratio', 'depth_mad_threshold',
            'maximum_depth_std_m', 'minimum_axis_ratio',
            'working_plane_z', 'minimum_object_height',
            'maximum_object_height', 'minimum_detection_confidence',
            'minimum_measurement_score', 'maximum_tilt_deg',
            'context_region_scale', 'approach_clearance_radius_m',
            'minimum_clearance_score',
            'minimum_surface_normal_alignment',
            'gripper.max_opening_m', 'gripper.min_opening_m',
            'gripper.opening_safety_margin_m',
            'gripper.finger_pad_length_m',
            'gripper.minimum_contact_height_m',
            'gripper.minimum_effective_width_m',
            'gripper.gripper_axis_offset_rad',
            'gripper.grasp_center_offset_m',
            'gripper.approach_clearance_m',
            'gripper.pregrasp_distance_m',
            'gripper.retreat_distance_m',
        )
        for name in numeric_names:
            if not math.isfinite(float(self.get_parameter(name).value)):
                raise RuntimeError('{0} must be finite'.format(name))
        topic_and_frame_names = (
            'detection_topic', 'legacy_target_topic', 'legacy_valid_topic',
            'depth_topic', 'color_camera_info_topic',
            'depth_camera_info_topic', 'camera_frame', 'world_frame',
        )
        for name in topic_and_frame_names:
            if not str(self.get_parameter(name).value).strip():
                raise RuntimeError('{0} must not be empty'.format(name))
        if (
            str(self.get_parameter('camera_frame').value)
            == str(self.get_parameter('world_frame').value)
        ):
            raise RuntimeError('camera_frame and world_frame must differ')
        if int(self.get_parameter('sync_queue_size').value) < 1:
            raise RuntimeError('sync_queue_size must be positive')
        for name in ('sync_slop_sec', 'max_detection_age_sec'):
            if float(self.get_parameter(name).value) <= 0.0:
                raise RuntimeError('{0} must be positive'.format(name))
        if float(self.get_parameter('tf_timeout_sec').value) < 0.0:
            raise RuntimeError('tf_timeout_sec must be nonnegative')
        min_depth = float(self.get_parameter('min_depth_m').value)
        max_depth = float(self.get_parameter('max_depth_m').value)
        if min_depth <= 0.0 or max_depth <= min_depth:
            raise RuntimeError('depth range must be positive and ordered')
        if float(self.get_parameter('depth_scale').value) <= 0.0:
            raise RuntimeError('depth_scale must be positive')
        if int(self.get_parameter('point_sampling_step').value) < 1:
            raise RuntimeError('point_sampling_step must be positive')
        margin = float(self.get_parameter('bbox_inner_margin_ratio').value)
        if not 0.0 <= margin < 0.5:
            raise RuntimeError('bbox_inner_margin_ratio must be in [0, 0.5)')
        if float(self.get_parameter('depth_mad_threshold').value) <= 0.0:
            raise RuntimeError('depth_mad_threshold must be positive')
        if not bool(self.get_parameter('use_fixed_working_plane').value):
            raise RuntimeError('V1 requires use_fixed_working_plane=true')
        for name in (
            'minimum_detection_confidence', 'minimum_measurement_score',
            'minimum_clearance_score',
            'minimum_surface_normal_alignment',
        ):
            value = float(self.get_parameter(name).value)
            if not 0.0 <= value <= 1.0:
                raise RuntimeError('{0} must be in [0, 1]'.format(name))
        if float(self.get_parameter('context_region_scale').value) < 1.0:
            raise RuntimeError('context_region_scale must be at least one')
        if float(self.get_parameter('approach_clearance_radius_m').value) <= 0.0:
            raise RuntimeError('approach_clearance_radius_m must be positive')
        self._pickup_region()
        self._exclusions()
        EstimatorConfig(
            working_plane_z=float(self.get_parameter('working_plane_z').value),
            minimum_object_height=float(self.get_parameter('minimum_object_height').value),
            maximum_object_height=float(self.get_parameter('maximum_object_height').value),
            minimum_valid_points=int(self.get_parameter('minimum_valid_points').value),
            maximum_depth_std_m=float(self.get_parameter('maximum_depth_std_m').value),
            minimum_axis_ratio=float(self.get_parameter('minimum_axis_ratio').value),
        )
        self._gripper_config()
        self._candidate_config()

    @staticmethod
    def _reject_runtime_parameter_changes(parameters):
        del parameters
        return SetParametersResult(
            successful=False,
            reason='Perception geometry parameters require a node restart',
        )

    def _create_publishers(self):
        self._measurement_valid_pub = self.create_publisher(Bool, '/vision/mcb/measurement_valid', 10)
        self._pose_pub = self.create_publisher(PoseStamped, '/vision/mcb/pose_3d', 10)
        self._size_pub = self.create_publisher(Vector3Stamped, '/vision/mcb/size_3d', 10)
        self._long_axis_pub = self.create_publisher(Vector3Stamped, '/vision/mcb/long_axis_3d', 10)
        self._short_axis_pub = self.create_publisher(Vector3Stamped, '/vision/mcb/short_axis_3d', 10)
        self._surface_normal_pub = self.create_publisher(Vector3Stamped, '/vision/mcb/surface_normal_3d', 10)
        self._distance_pub = self.create_publisher(Float32, '/vision/mcb/distance', 10)
        self._quality_pub = self.create_publisher(Float32MultiArray, '/vision/mcb/measurement_quality', 10)
        self._grasp_feasible_pub = self.create_publisher(Bool, '/vision/mcb/grasp_feasible', 10)
        self._grasp_reason_pub = self.create_publisher(String, '/vision/mcb/grasp_reason', 10)
        self._recommended_pose_pub = self.create_publisher(PoseStamped, '/vision/mcb/recommended_grasp_pose', 10)
        self._recommended_pregrasp_pub = self.create_publisher(PoseStamped, '/vision/mcb/recommended_pregrasp_pose', 10)
        self._recommended_width_pub = self.create_publisher(Float32, '/vision/mcb/recommended_grasp_width', 10)
        self._recommended_type_pub = self.create_publisher(String, '/vision/mcb/recommended_grasp_type', 10)
        self._candidates_pub = self.create_publisher(PoseArray, '/vision/mcb/grasp_candidates', 10)
        self._candidate_metrics_pub = self.create_publisher(Float32MultiArray, '/vision/mcb/grasp_candidate_metrics', 10)
        self._candidate_pregrasps_pub = self.create_publisher(PoseArray, '/vision/mcb/grasp_candidate_pregrasp_poses', 10)
        self._candidate_contacts_pub = self.create_publisher(PoseArray, '/vision/mcb/grasp_candidate_contact_points', 10)
        self._candidate_vectors_pub = self.create_publisher(Float32MultiArray, '/vision/mcb/grasp_candidate_vectors', 10)
        self._candidate_contact_widths_pub = self.create_publisher(Float32MultiArray, '/vision/mcb/grasp_candidate_contact_widths', 10)
        self._candidate_types_pub = self.create_publisher(String, '/vision/mcb/grasp_candidate_types', 10)
        self._candidate_reasons_pub = self.create_publisher(String, '/vision/mcb/grasp_candidate_reasons', 10)
        self._candidate_clearance_poses_pub = self.create_publisher(PoseArray, '/vision/mcb/grasp_candidate_clearance_poses', 10)
        self._candidate_retreat_poses_pub = self.create_publisher(PoseArray, '/vision/mcb/grasp_candidate_retreat_poses', 10)
        self._markers_pub = self.create_publisher(MarkerArray, '/vision/mcb/debug_markers', 10)
        self._cloud_pub = self.create_publisher(PointCloud2, '/vision/mcb/debug_object_cloud', 10)

    def _create_common_subscriptions(self):
        self.create_subscription(CameraInfo, str(self.get_parameter('color_camera_info_topic').value), self._color_info_callback, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, str(self.get_parameter('depth_camera_info_topic').value), self._depth_info_callback, qos_profile_sensor_data)

    def _create_strict_synchronizer(self):
        self._detection_filter = Subscriber(self, Detection2DArray, str(self.get_parameter('detection_topic').value))
        self._depth_filter = Subscriber(self, Image, str(self.get_parameter('depth_topic').value), qos_profile=qos_profile_sensor_data)
        self._synchronizer = ApproximateTimeSynchronizer(
            [self._detection_filter, self._depth_filter],
            int(self.get_parameter('sync_queue_size').value),
            self._sync_slop,
        )
        self._synchronizer.registerCallback(self._synchronized_callback)

    def _create_legacy_subscriptions(self):
        self.create_subscription(Float32MultiArray, str(self.get_parameter('legacy_target_topic').value), self._legacy_target_callback, 10)
        self.create_subscription(Bool, str(self.get_parameter('legacy_valid_topic').value), self._legacy_valid_callback, 10)
        self.create_subscription(Image, str(self.get_parameter('depth_topic').value), self._legacy_depth_callback, qos_profile_sensor_data)

    def _color_info_callback(self, message):
        self._color_info = message

    def _depth_info_callback(self, message):
        self._depth_info = message

    def _legacy_target_callback(self, message):
        if len(message.data) != 7:
            self._legacy_target = None
            self._publish_invalid('LEGACY_TARGET_MALFORMED')
            return
        self._legacy_target = tuple(float(value) for value in message.data)
        self._legacy_received_ns = self.get_clock().now().nanoseconds
        self._last_detection_ns = self._legacy_received_ns

    def _legacy_valid_callback(self, message):
        self._legacy_valid = bool(message.data)
        if not self._legacy_valid:
            self._legacy_target = None
            self._publish_invalid('NO_DETECTION')

    @staticmethod
    def _stamp_seconds(stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _synchronized_callback(self, detection_array, depth_message):
        now_ns = self.get_clock().now().nanoseconds
        self._last_detection_ns = now_ns
        self._last_depth_ns = now_ns
        difference = abs(
            self._stamp_seconds(detection_array.header.stamp)
            - self._stamp_seconds(depth_message.header.stamp)
        )
        if difference > self._sync_slop:
            self._publish_invalid('SYNCHRONIZATION_FAILED')
            return
        detection_age = self._stamp_seconds(self.get_clock().now().to_msg()) - self._stamp_seconds(detection_array.header.stamp)
        if detection_age < -self._sync_slop:
            self._publish_invalid('DETECTION_TIMESTAMP_IN_FUTURE')
            return
        if detection_age > self._max_age:
            self._publish_invalid('DETECTION_STALE')
            return
        if len(detection_array.detections) != 1:
            self._publish_invalid('NO_DETECTION' if not detection_array.detections else 'AMBIGUOUS_DETECTION')
            return
        detection = detection_array.detections[0]
        if (
            self._color_info is not None
            and detection_array.header.frame_id
            != self._color_info.header.frame_id
        ):
            self._publish_invalid('RGB_DETECTION_FRAME_MISMATCH')
            return
        confidence = detection.results[0].hypothesis.score if detection.results else 0.0
        orientation = detection.id == 'orientation_valid'
        region = DetectionRegion(
            detection.bbox.center.position.x,
            detection.bbox.center.position.y,
            detection.bbox.size_x,
            detection.bbox.size_y,
            detection.bbox.center.theta if orientation else 0.0,
            orientation,
        )
        self._process(depth_message, region, float(confidence))

    def _legacy_depth_callback(self, depth_message):
        now_ns = self.get_clock().now().nanoseconds
        self._last_depth_ns = now_ns
        if not self._legacy_valid or self._legacy_target is None:
            self._publish_invalid('NO_DETECTION')
            return
        if self._legacy_received_ns is None or (now_ns - self._legacy_received_ns) * 1e-9 > self._max_age:
            self._publish_invalid('DETECTION_STALE_LEGACY_UNSTAMPED')
            return
        u, v, long_side, short_side, angle, confidence, orientation = self._legacy_target
        region = DetectionRegion(u, v, long_side, short_side, angle if orientation >= 0.5 else 0.0, orientation >= 0.5)
        self._process(depth_message, region, confidence)

    def _camera_info_valid(self, message):
        return bool(
            message is not None
            and message.width > 0 and message.height > 0
            and len(message.k) == 9 and len(message.p) == 12
            and message.k[0] > 0.0 and message.k[4] > 0.0
            and all(math.isfinite(float(value)) for value in tuple(message.k) + tuple(message.p) + tuple(message.d))
            and bool(message.distortion_model)
        )

    def _infos_aligned(self):
        if not self._camera_info_valid(self._color_info) or not self._camera_info_valid(self._depth_info):
            return False
        if not (
            self._color_info.width == self._depth_info.width
            and self._color_info.height == self._depth_info.height
            and self._color_info.header.frame_id == self._depth_info.header.frame_id
            and self._color_info.distortion_model == self._depth_info.distortion_model
            and all(abs(float(value)) <= 1e-6 for value in self._color_info.d)
            and all(abs(float(value)) <= 1e-6 for value in self._depth_info.d)
        ):
            return False
        return all(
            math.isclose(
                float(self._color_info.k[index]),
                float(self._depth_info.k[index]),
                rel_tol=1e-5,
                abs_tol=1e-6,
            )
            for index in range(9)
        ) and all(
            math.isclose(
                float(self._color_info.p[index]),
                float(self._depth_info.p[index]),
                rel_tol=1e-5,
                abs_tol=1e-6,
            )
            for index in range(12)
        )

    def _pickup_region(self):
        return NormalizedRegion(
            bool(self.get_parameter('pickup_roi.enabled').value),
            float(self.get_parameter('pickup_roi.x_min').value),
            float(self.get_parameter('pickup_roi.y_min').value),
            float(self.get_parameter('pickup_roi.x_max').value),
            float(self.get_parameter('pickup_roi.y_max').value),
        )

    def _exclusions(self):
        values = [float(value) for value in (self.get_parameter('static_exclusion_regions').value or [])]
        if len(values) % 4:
            raise RuntimeError(
                'static_exclusion_regions must contain groups of four values'
            )
        return tuple(NormalizedRegion(True, *values[index:index + 4]) for index in range(0, len(values), 4))

    def _process(self, depth_message, region, confidence):
        try:
            self._process_impl(depth_message, region, confidence)
        except Exception as exc:  # Final callback boundary: fail closed.
            self.get_logger().error(
                '三维感知回调安全失效: {0}'.format(exc)
            )
            self._publish_invalid(
                'PROCESSING_FAILED: {0}'.format(exc)
            )

    def _process_impl(self, depth_message, region, confidence):
        if not bool(self.get_parameter('use_fixed_working_plane').value):
            self._publish_invalid('WORKING_PLANE_UNAVAILABLE')
            return
        if not self._infos_aligned():
            self._publish_invalid('CAMERA_INFO_UNAVAILABLE_OR_UNALIGNED')
            return
        if depth_message.width != self._depth_info.width or depth_message.height != self._depth_info.height:
            self._publish_invalid('DEPTH_CAMERA_INFO_SIZE_MISMATCH')
            return
        if not (
            depth_message.header.frame_id == self._depth_info.header.frame_id
            == self._camera_frame
        ):
            self._publish_invalid('DEPTH_CAMERA_FRAME_MISMATCH')
            return
        try:
            allowed, roi_reason = detection_allowed_by_regions(
                region.center_u, region.center_v,
                depth_message.width, depth_message.height,
                self._pickup_region(), self._exclusions(),
            )
        except (RuntimeError, ValueError) as exc:
            self._publish_invalid('CONFIGURATION_INVALID: {0}'.format(exc))
            return
        if not allowed:
            self._publish_invalid(roi_reason)
            return
        intrinsics = CameraIntrinsics(
            float(self._depth_info.k[0]), float(self._depth_info.k[4]),
            float(self._depth_info.k[2]), float(self._depth_info.k[5]),
            int(self._depth_info.width), int(self._depth_info.height),
        )
        try:
            depth_image = self._bridge.imgmsg_to_cv2(depth_message, desired_encoding='passthrough')
            extraction = extract_camera_points(
                depth_image, depth_message.encoding, intrinsics, region,
                float(self.get_parameter('depth_scale').value),
                float(self.get_parameter('min_depth_m').value),
                float(self.get_parameter('max_depth_m').value),
                int(self.get_parameter('point_sampling_step').value),
                float(self.get_parameter('bbox_inner_margin_ratio').value),
                float(self.get_parameter('depth_mad_threshold').value),
            )
        except ValueError as exc:
            self._publish_invalid('DEPTH_ENCODING_OR_GEOMETRY_ERROR: {0}'.format(exc))
            return
        except Exception as exc:
            self._publish_invalid('DEPTH_CONVERSION_FAILED: {0}'.format(exc))
            return
        if extraction.point_count < self._minimum_points:
            self._publish_invalid('INSUFFICIENT_DEPTH_POINTS', extraction)
            return
        try:
            transform = self._tf_buffer.lookup_transform(
                self._world_frame,
                depth_message.header.frame_id or self._camera_frame,
                Time.from_msg(depth_message.header.stamp),
                timeout=Duration(seconds=float(self.get_parameter('tf_timeout_sec').value)),
            )
        except TransformException as exc:
            self._publish_invalid('TF_UNAVAILABLE: {0}'.format(exc), extraction)
            return
        quaternion = transform.transform.rotation
        try:
            rotation = quaternion_to_rotation_matrix((quaternion.x, quaternion.y, quaternion.z, quaternion.w))
        except ValueError as exc:
            self._publish_invalid('TF_INVALID: {0}'.format(exc), extraction)
            return
        translation_message = transform.transform.translation
        translation = (translation_message.x, translation_message.y, translation_message.z)
        points_world = transform_points(extraction.points_camera, rotation, translation)
        context_scale = max(1.0, float(self.get_parameter('context_region_scale').value))
        context_region = DetectionRegion(
            region.center_u, region.center_v,
            region.long_side_px * context_scale,
            region.short_side_px * context_scale,
            region.angle_rad, region.orientation_valid,
        )
        try:
            context_extraction = extract_camera_points(
                depth_image, depth_message.encoding, intrinsics, context_region,
                float(self.get_parameter('depth_scale').value),
                float(self.get_parameter('min_depth_m').value),
                float(self.get_parameter('max_depth_m').value),
                int(self.get_parameter('point_sampling_step').value),
                0.0, float(self.get_parameter('depth_mad_threshold').value),
                apply_mad=False,
            )
            context_world = transform_points(
                context_extraction.points_camera, rotation, translation
            )
        except (ValueError, TypeError):
            context_world = points_world
        estimator_config = EstimatorConfig(
            working_plane_z=float(self.get_parameter('working_plane_z').value),
            minimum_object_height=float(self.get_parameter('minimum_object_height').value),
            maximum_object_height=float(self.get_parameter('maximum_object_height').value),
            minimum_valid_points=self._minimum_points,
            maximum_depth_std_m=float(self.get_parameter('maximum_depth_std_m').value),
            minimum_axis_ratio=float(self.get_parameter('minimum_axis_ratio').value),
        )
        measurement = estimate_visible_object(
            points_world, extraction.points_camera, estimator_config, confidence,
            extraction.valid_depth_ratio, extraction.depth_std_m, region.orientation_valid,
        )
        if not measurement.measurement_valid:
            self._publish_invalid(measurement.reason, measurement)
            return
        analysis = analyze_grasp_feasibility(
            self._gripper_config(),
            measurement_valid=measurement.measurement_valid,
            dimension_valid=measurement.dimension_valid,
            orientation_valid=measurement.orientation_valid,
            normal_valid=measurement.normal_valid,
            tf_valid=True, depth_valid=True, inside_pickup_roi=True,
            approach_clear=True, occlusion_score=measurement.occlusion_score,
            point_count=measurement.point_count,
            minimum_valid_points=self._minimum_points,
            detection_confidence=measurement.detection_confidence,
            minimum_detection_confidence=float(self.get_parameter('minimum_detection_confidence').value),
            measurement_score=measurement.measurement_score,
            minimum_measurement_score=float(self.get_parameter('minimum_measurement_score').value),
            length_m=measurement.length_m, width_m=measurement.width_m,
            height_m=measurement.height_m,
            long_side_safe=bool(
                self.get_parameter('gripper.long_side_safe').value
            ),
        )
        if not analysis.feasible:
            self._publish_measurement(depth_message.header.stamp, measurement)
            self._publish_grasp_failure(analysis.reason)
            self._publish_candidates(depth_message.header.stamp, (), None)
            self._publish_markers(depth_message.header.stamp, measurement, (), None)
            return
        config = self._candidate_config()
        try:
            candidates = generate_grasp_candidates(
                center_world=measurement.center_world,
                long_axis_world=measurement.long_axis_world,
                short_axis_world=measurement.short_axis_world,
                surface_normal_world=measurement.surface_normal_world,
                length_m=measurement.length_m,
                width_m=measurement.width_m,
                height_m=measurement.height_m,
                short_feasible=analysis.short_side.feasible,
                short_required_width_m=analysis.short_side.required_width_m,
                long_feasible=analysis.long_side.feasible,
                long_required_width_m=analysis.long_side.required_width_m,
                detection_confidence=measurement.detection_confidence,
                measurement_score=measurement.measurement_score,
                occlusion_score=measurement.occlusion_score,
                short_clearance_score=analysis.short_side.clearance_score,
                long_clearance_score=analysis.long_side.clearance_score,
                config=config,
            )
        except (ValueError, ArithmeticError) as exc:
            self._publish_grasp_failure(
                'CANDIDATE_GENERATION_FAILED: {0}'.format(exc)
            )
            self._publish_candidates(depth_message.header.stamp, (), None)
            return
        try:
            clearances = self._candidate_clearances(
                candidates, context_world, measurement
            )
            candidates = generate_grasp_candidates(
                center_world=measurement.center_world,
                long_axis_world=measurement.long_axis_world,
                short_axis_world=measurement.short_axis_world,
                surface_normal_world=measurement.surface_normal_world,
                length_m=measurement.length_m,
                width_m=measurement.width_m,
                height_m=measurement.height_m,
                short_feasible=analysis.short_side.feasible,
                short_required_width_m=analysis.short_side.required_width_m,
                long_feasible=analysis.long_side.feasible,
                long_required_width_m=analysis.long_side.required_width_m,
                detection_confidence=measurement.detection_confidence,
                measurement_score=measurement.measurement_score,
                occlusion_score=measurement.occlusion_score,
                short_clearance_score=analysis.short_side.clearance_score,
                long_clearance_score=analysis.long_side.clearance_score,
                config=config,
                clearance_overrides=clearances,
            )
        except (ValueError, ArithmeticError) as exc:
            self._publish_grasp_failure(
                'CANDIDATE_CLEARANCE_FAILED: {0}'.format(exc)
            )
            self._publish_candidates(depth_message.header.stamp, (), None)
            return
        recommended = select_recommended_candidate(candidates)
        self._publish_measurement(depth_message.header.stamp, measurement)
        self._publish_candidates(depth_message.header.stamp, candidates, recommended)
        if recommended is None:
            self._publish_grasp_failure('APPROACH_BLOCKED')
        else:
            self._publish_recommendation(depth_message.header.stamp, recommended)
        self._publish_markers(depth_message.header.stamp, measurement, candidates, recommended)
        if self._publish_debug_pointcloud:
            self._cloud_pub.publish(self._pointcloud_message(depth_message.header.stamp, points_world))

    def _gripper_config(self):
        return GripperConfig(
            max_opening_m=float(self.get_parameter('gripper.max_opening_m').value),
            min_opening_m=float(self.get_parameter('gripper.min_opening_m').value),
            opening_safety_margin_m=float(self.get_parameter('gripper.opening_safety_margin_m').value),
            finger_pad_length_m=float(self.get_parameter('gripper.finger_pad_length_m').value),
            minimum_contact_height_m=float(self.get_parameter('gripper.minimum_contact_height_m').value),
            minimum_effective_width_m=float(self.get_parameter('gripper.minimum_effective_width_m').value),
        )

    def _candidate_config(self):
        return CandidateConfig(
            closing_axis=str(self.get_parameter('gripper.closing_axis').value),
            gripper_axis_offset_rad=float(self.get_parameter('gripper.gripper_axis_offset_rad').value),
            grasp_center_offset_m=float(self.get_parameter('gripper.grasp_center_offset_m').value),
            approach_clearance_m=float(self.get_parameter('gripper.approach_clearance_m').value),
            pregrasp_distance_m=float(self.get_parameter('gripper.pregrasp_distance_m').value),
            retreat_distance_m=float(self.get_parameter('gripper.retreat_distance_m').value),
            angled_grasp_enabled=bool(self.get_parameter('angled_grasp_enabled').value),
            angled_grasp_tilts_deg=tuple(self.get_parameter('angled_grasp_tilts_deg').value),
            maximum_tilt_deg=float(self.get_parameter('maximum_tilt_deg').value),
            working_plane_z=float(self.get_parameter('working_plane_z').value),
            minimum_clearance_score=float(self.get_parameter('minimum_clearance_score').value),
            minimum_surface_normal_alignment=float(self.get_parameter('minimum_surface_normal_alignment').value),
            max_opening_m=float(
                self.get_parameter('gripper.max_opening_m').value
            ),
        )

    @staticmethod
    def _distance_to_segment(point, start, end):
        segment = tuple(end[index] - start[index] for index in range(3))
        relative = tuple(point[index] - start[index] for index in range(3))
        denominator = sum(value * value for value in segment)
        fraction = max(0.0, min(1.0, sum(relative[index] * segment[index] for index in range(3)) / max(denominator, 1e-12)))
        nearest = tuple(start[index] + fraction * segment[index] for index in range(3))
        return math.sqrt(sum((point[index] - nearest[index]) ** 2 for index in range(3)))

    def _candidate_clearances(self, candidates, object_points, measurement):
        radius = float(self.get_parameter('approach_clearance_radius_m').value)
        overrides = {}
        for candidate in candidates:
            # Ignore the target's own OBB; count only points outside it that block the sampled corridor.
            obstacles = 0
            for point in object_points:
                delta = tuple(point[index] - measurement.center_world[index] for index in range(3))
                inside_xy = (
                    abs(delta[0] * measurement.long_axis_world[0] + delta[1] * measurement.long_axis_world[1]) <= measurement.length_m * 0.55
                    and abs(delta[0] * measurement.short_axis_world[0] + delta[1] * measurement.short_axis_world[1]) <= measurement.width_m * 0.55
                )
                if inside_xy:
                    continue
                if self._distance_to_segment(point, candidate.pregrasp_pose.position, candidate.grasp_pose.position) < radius:
                    obstacles += 1
            overrides[candidate.grasp_type] = 1.0 / (1.0 + obstacles / 5.0)
        return overrides

    def _publish_measurement(self, stamp, measurement):
        self._measurement_valid_pub.publish(Bool(data=True))
        pose = PoseStamped(header=Header(stamp=stamp, frame_id=self._world_frame))
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = measurement.center_world
        pose.pose.orientation.z = math.sin(measurement.yaw_world / 2.0)
        pose.pose.orientation.w = math.cos(measurement.yaw_world / 2.0)
        self._pose_pub.publish(pose)
        size = Vector3Stamped(header=pose.header)
        size.vector = Vector3(x=measurement.length_m, y=measurement.width_m, z=measurement.height_m)
        self._size_pub.publish(size)
        for publisher, values in (
            (self._long_axis_pub, measurement.long_axis_world),
            (self._short_axis_pub, measurement.short_axis_world),
            (self._surface_normal_pub, measurement.surface_normal_world),
        ):
            axis = Vector3Stamped(header=pose.header)
            axis.vector = Vector3(
                x=float(values[0]), y=float(values[1]), z=float(values[2])
            )
            publisher.publish(axis)
        self._distance_pub.publish(Float32(data=float(measurement.distance_camera_m)))
        self._quality_pub.publish(Float32MultiArray(data=[
            float(measurement.point_count), float(measurement.valid_depth_ratio),
            float(measurement.depth_std_m), float(measurement.measurement_score),
            float(measurement.dimension_valid), float(measurement.orientation_valid),
            float(measurement.normal_valid),
        ]))
        self._last_was_valid = True

    def _publish_recommendation(self, stamp, candidate):
        self._grasp_feasible_pub.publish(Bool(data=True))
        self._grasp_reason_pub.publish(String(data='OK'))
        self._recommended_pose_pub.publish(self._pose_stamped(stamp, candidate.grasp_pose))
        self._recommended_pregrasp_pub.publish(self._pose_stamped(stamp, candidate.pregrasp_pose))
        self._recommended_width_pub.publish(Float32(data=float(candidate.recommended_width_m)))
        self._recommended_type_pub.publish(String(data=candidate.grasp_type))
        self._last_reason = 'OK'

    def _publish_grasp_failure(self, reason):
        self._grasp_feasible_pub.publish(Bool(data=False))
        self._grasp_reason_pub.publish(String(data=str(reason)))
        self._last_reason = str(reason)

    def _pose_stamped(self, stamp, simple_pose):
        message = PoseStamped(header=Header(stamp=stamp, frame_id=self._world_frame))
        self._fill_pose(message.pose, simple_pose)
        return message

    @staticmethod
    def _fill_pose(message, simple_pose):
        message.position.x, message.position.y, message.position.z = simple_pose.position
        message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w = simple_pose.orientation

    def _publish_candidates(self, stamp, candidates, recommended):
        array = PoseArray(header=Header(stamp=stamp, frame_id=self._world_frame))
        pregrasps = PoseArray(header=array.header)
        clearance_poses = PoseArray(header=array.header)
        retreat_poses = PoseArray(header=array.header)
        contacts = PoseArray(header=array.header)
        metrics = []
        vectors = []
        contact_widths = []
        types = []
        reasons = []
        for candidate in candidates:
            pose = Pose()
            self._fill_pose(pose, candidate.grasp_pose)
            array.poses.append(pose)
            pregrasp = Pose()
            self._fill_pose(pregrasp, candidate.pregrasp_pose)
            pregrasps.poses.append(pregrasp)
            clearance_pose = Pose()
            self._fill_pose(
                clearance_pose, candidate.approach_clearance_pose
            )
            clearance_poses.poses.append(clearance_pose)
            retreat_pose = Pose()
            self._fill_pose(retreat_pose, candidate.retreat_pose)
            retreat_poses.poses.append(retreat_pose)
            for point in (candidate.contact_point_left, candidate.contact_point_right):
                contact = Pose()
                contact.position.x, contact.position.y, contact.position.z = point
                contact.orientation.w = 1.0
                contacts.poses.append(contact)
            metrics.extend([
                float(candidate.score), float(candidate.recommended_width_m),
                float(candidate.tilt_rad), 1.0 if candidate.closing_axis == 'x' else 2.0,
                float(candidate.clearance_score), 1.0 if candidate.feasible else 0.0,
            ])
            vectors.extend([
                float(candidate.approach_vector[0]),
                float(candidate.approach_vector[1]),
                float(candidate.approach_vector[2]),
                float(candidate.retreat_vector[0]),
                float(candidate.retreat_vector[1]),
                float(candidate.retreat_vector[2]),
            ])
            contact_widths.append(float(candidate.contact_width_m))
            types.append(candidate.grasp_type)
            reasons.append(candidate.reason)
        self._candidates_pub.publish(array)
        self._candidate_metrics_pub.publish(Float32MultiArray(data=metrics))
        self._candidate_pregrasps_pub.publish(pregrasps)
        self._candidate_clearance_poses_pub.publish(clearance_poses)
        self._candidate_retreat_poses_pub.publish(retreat_poses)
        self._candidate_contacts_pub.publish(contacts)
        self._candidate_vectors_pub.publish(Float32MultiArray(data=vectors))
        self._candidate_contact_widths_pub.publish(Float32MultiArray(data=contact_widths))
        self._candidate_types_pub.publish(String(data='\n'.join(types)))
        self._candidate_reasons_pub.publish(String(data='\n'.join(reasons)))

    def _publish_invalid(self, reason, quality=None):
        self._measurement_valid_pub.publish(Bool(data=False))
        self._publish_grasp_failure(reason)
        if quality is None:
            data = [0.0] * 7
        else:
            data = [
                float(getattr(quality, 'point_count', 0.0)),
                float(getattr(quality, 'valid_depth_ratio', 0.0)),
                float(getattr(quality, 'depth_std_m', 0.0)),
                float(getattr(quality, 'measurement_score', 0.0)),
                float(getattr(quality, 'dimension_valid', False)),
                float(getattr(quality, 'orientation_valid', False)),
                float(getattr(quality, 'normal_valid', False)),
            ]
        self._quality_pub.publish(Float32MultiArray(data=data))
        stamp = self.get_clock().now().to_msg()
        self._publish_candidates(stamp, (), None)
        delete_all = Marker(action=Marker.DELETEALL)
        self._markers_pub.publish(MarkerArray(markers=[delete_all]))
        self._last_was_valid = False
        self._last_reason = str(reason)

    def _watchdog(self):
        now = self.get_clock().now().nanoseconds
        if self._last_depth_ns is None and (now - self._startup_ns) * 1e-9 > self._max_age:
            if self._last_reason != 'DEPTH_MESSAGE_MISSING':
                self._publish_invalid('DEPTH_MESSAGE_MISSING')
            return
        if self._last_depth_ns is not None and (now - self._last_depth_ns) * 1e-9 > self._max_age:
            if self._last_was_valid or self._last_reason != 'DEPTH_MESSAGE_STALE':
                self._publish_invalid('DEPTH_MESSAGE_STALE')

    @staticmethod
    def _marker(marker_id, namespace, marker_type, stamp, frame):
        marker = Marker()
        marker.header = Header(stamp=stamp, frame_id=frame)
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.lifetime = Duration(seconds=0.5).to_msg()
        return marker

    @staticmethod
    def _point(values):
        return Point(x=float(values[0]), y=float(values[1]), z=float(values[2]))

    def _arrow(self, marker_id, namespace, stamp, start, vector, color, scale=1.0):
        marker = self._marker(marker_id, namespace, Marker.ARROW, stamp, self._world_frame)
        marker.points = [self._point(start), self._point(tuple(start[index] + vector[index] * scale for index in range(3)))]
        marker.scale = Vector3(x=0.006, y=0.012, z=0.018)
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        return marker

    def _publish_markers(self, stamp, measurement, candidates, recommended):
        if not self._publish_debug_markers:
            return
        markers = []
        center = self._marker(0, 'object_center', Marker.SPHERE, stamp, self._world_frame)
        center.pose.position = self._point(measurement.center_world)
        center.scale = Vector3(x=0.018, y=0.018, z=0.018)
        center.color.r, center.color.g, center.color.b, center.color.a = (1.0, 0.8, 0.0, 1.0)
        markers.append(center)
        markers.append(self._arrow(0, 'long_axis', stamp, measurement.center_world, measurement.long_axis_world, (0.0, 1.0, 1.0, 1.0), measurement.length_m / 2.0))
        markers.append(self._arrow(0, 'short_axis', stamp, measurement.center_world, measurement.short_axis_world, (1.0, 1.0, 0.0, 1.0), measurement.width_m / 2.0))
        markers.append(self._arrow(0, 'surface_normal', stamp, measurement.center_world, measurement.surface_normal_world, (0.2, 0.4, 1.0, 1.0), 0.08))
        box = self._marker(0, 'visible_obb', Marker.CUBE, stamp, self._world_frame)
        box.pose.position = self._point(measurement.center_world)
        box.pose.orientation.z = math.sin(measurement.yaw_world / 2.0)
        box.pose.orientation.w = math.cos(measurement.yaw_world / 2.0)
        box.scale = Vector3(x=measurement.length_m, y=measurement.width_m, z=measurement.height_m)
        box.color.r, box.color.g, box.color.b, box.color.a = (0.1, 0.8, 0.2, 0.22)
        markers.append(box)
        for index, candidate in enumerate(candidates):
            highlighted = recommended is candidate
            color = (0.0, 1.0, 0.0, 1.0) if highlighted else ((0.2, 0.5, 1.0, 0.8) if candidate.feasible else (1.0, 0.1, 0.1, 0.8))
            start = candidate.pregrasp_pose.position
            delta = tuple(candidate.grasp_pose.position[i] - start[i] for i in range(3))
            markers.append(self._arrow(index, 'candidate_approach', stamp, start, delta, color, 1.0))
            for side, contact in enumerate((candidate.contact_point_left, candidate.contact_point_right)):
                contact_marker = self._marker(index * 2 + side, 'contact_points', Marker.SPHERE, stamp, self._world_frame)
                contact_marker.pose.position = self._point(contact)
                contact_marker.scale = Vector3(x=0.010, y=0.010, z=0.010)
                contact_marker.color.r, contact_marker.color.g, contact_marker.color.b, contact_marker.color.a = color
                markers.append(contact_marker)
            if not candidate.feasible:
                text = self._marker(index, 'candidate_reasons', Marker.TEXT_VIEW_FACING, stamp, self._world_frame)
                text.pose.position = self._point(candidate.pregrasp_pose.position)
                text.pose.position.z += 0.02
                text.scale.z = 0.025
                text.color.r, text.color.g, text.color.b, text.color.a = color
                text.text = candidate.reason
                markers.append(text)
        if recommended is not None:
            axis_length = 0.04
            axes = self._quaternion_axes(recommended.grasp_pose.orientation)
            colors = (
                (1.0, 0.0, 0.0, 1.0),
                (0.0, 1.0, 0.0, 1.0),
                (0.0, 0.0, 1.0, 1.0),
            )
            for index, (axis, color) in enumerate(zip(axes, colors)):
                markers.append(self._arrow(index, 'recommended_pose_axes', stamp, recommended.grasp_pose.position, axis, color, axis_length))
        self._markers_pub.publish(MarkerArray(markers=markers))

    @staticmethod
    def _quaternion_axes(quaternion):
        rotation = quaternion_to_rotation_matrix(quaternion)
        return tuple(tuple(rotation[row][column] for row in range(3)) for column in range(3))

    def _pointcloud_message(self, stamp, points):
        message = PointCloud2()
        message.header = Header(stamp=stamp, frame_id=self._world_frame)
        message.height = 1
        message.width = len(points)
        message.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        message.is_bigendian = False
        message.point_step = 12
        message.row_step = 12 * len(points)
        message.is_dense = all(all(math.isfinite(value) for value in point) for point in points)
        message.data = b''.join(struct.pack('<fff', *point) for point in points)
        return message


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Mcb3DGraspNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

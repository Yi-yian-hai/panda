"""ROS/Gazebo orchestration for one deterministic Pilot30 sample."""

from pathlib import Path
import time

from vision.mcb_synthetic.capture import stamp_seconds
from vision.mcb_synthetic.gazebo_client import DATASET_TARGET_ENTITY
from vision.mcb_synthetic.generator_node import (
    GenerationError,
    _position_tuple,
    _quaternion_tuple,
    _rpy_from_quaternion,
    _transform_matrix,
    capture_scene_change_stamp,
    create_generator_node_class,
    validate_required_scene_entities,
)
from vision.mcb_synthetic.projection import project_model_geometry
from vision.mcb_synthetic.types import CameraModel, ScenePose
from vision.workpiece_profile import load_workpiece_catalog

from .generator_node import (
    PoseAdmissionError,
    sample_scene_pose,
    serialize_single_target_label,
    validate_pilot_profile,
    validate_single_target_projection,
)
from .metadata import build_pilot_metadata
from .planning import build_pilot30_plans, pilot_plan_for_index
from .representation_geometry import load_visual_representation_geometry
from .writer import MultiWorkpieceDatasetWriter, PilotSamplePayload


def wait_for_stable_absence(
        query, required_confirmations=10, maximum_checks=50, pause=None):
    """Require consecutive absent states before a deleted name is reused."""
    required_confirmations = int(required_confirmations)
    maximum_checks = int(maximum_checks)
    if required_confirmations < 1 or maximum_checks < required_confirmations:
        raise ValueError("ENTITY_ABSENCE_STABILITY_CONFIG_INVALID")
    consecutive = 0
    for check_index in range(maximum_checks):
        if bool(query().success):
            consecutive = 0
        else:
            consecutive += 1
            if consecutive >= required_confirmations:
                return True
        if pause is not None and check_index + 1 < maximum_checks:
            pause()
    raise GenerationError("ENTITY_ABSENCE_STABILITY_TIMEOUT")


def execute_pose_attempts(
        maximum_attempts, operation, cleanup, on_rejection=None,
        before_retry=None):
    """Execute exactly maximum_attempts total pose attempts, numbered at zero."""
    maximum_attempts = int(maximum_attempts)
    if maximum_attempts < 1:
        raise ValueError("MAXIMUM_SAMPLE_RETRIES_INVALID")
    last_error = None
    for attempt_index in range(maximum_attempts):
        admission_error = None
        try:
            return operation(attempt_index)
        except PoseAdmissionError as exc:
            last_error = exc
            admission_error = exc
        finally:
            cleanup()
        if on_rejection is not None:
            on_rejection(attempt_index, admission_error)
        if attempt_index + 1 < maximum_attempts and before_retry is not None:
            before_retry()
    raise GenerationError(
        "MAXIMUM_SAMPLE_RETRIES_EXCEEDED", str(last_error))


def create_multi_workpiece_generator_node_class():
    """Create the ROS class lazily; importing this module does not initialize ROS."""
    try:
        from ament_index_python.packages import get_package_share_directory
    except ImportError as exc:
        raise RuntimeError("ROS 2 ament index is required") from exc

    BaseNode = create_generator_node_class()

    class MultiWorkpieceSyntheticGeneratorNode(BaseNode):
        """Generate exactly one approved Pilot plan index per invocation."""

        def __init__(self):
            super().__init__()
            self.declare_parameter("pilot_profile", "pilot30_v1")

        def _make_pilot_sample(
                self, plan, profile, geometry, model_xml, writer, attempt_index):
            pose = sample_scene_pose(
                plan, geometry,
                self._number("pickup_center_x"),
                self._number("pickup_center_y"),
                self._number("position_x_half_range_m"),
                self._number("position_y_half_range_m"),
                self._number("working_plane_z"),
                self._number("plane_clearance_m"),
                attempt_index=attempt_index,
            )
            self._spawn_target(model_xml, pose)
            self._set_target_pose(pose)
            scene_stamp = capture_scene_change_stamp(self.get_clock())
            self._capture.scene_changed(scene_stamp)
            rgb_message, depth_message = self._capture.wait(
                self._number("frame_wait_timeout_sec"))
            camera_info = self._camera_info
            transform_stamped = self._lookup_transform()
            truth_pose_message = self._truth_pose()
            truth_position = _position_tuple(truth_pose_message.position)
            truth_quaternion = _quaternion_tuple(truth_pose_message.orientation)
            truth_rpy = _rpy_from_quaternion(truth_quaternion)
            truth_pose = ScenePose(
                truth_position, truth_quaternion,
                truth_rpy[0], truth_rpy[1], truth_rpy[2])
            camera = CameraModel(
                int(camera_info.width), int(camera_info.height),
                float(camera_info.k[0]), float(camera_info.k[4]),
                float(camera_info.k[2]), float(camera_info.k[5]),
                str(camera_info.distortion_model), self._string("camera_frame"))
            try:
                projection = project_model_geometry(
                    geometry, truth_pose,
                    _transform_matrix(transform_stamped.transform), camera)
                validate_single_target_projection(
                    projection, self._number("minimum_projected_area_px"))
            except PoseAdmissionError:
                raise
            except ValueError as exc:
                raise PoseAdmissionError(
                    "TARGET_PROJECTION_INVALID", str(exc)) from exc
            label = serialize_single_target_label(profile, projection)
            rgb_png, depth_npy, preview_png, unused_dtype, unused_scale = (
                self._encode_images(
                    rgb_message, depth_message, projection,
                    review_caption=f"{plan.sample_id} {plan.class_name}"))
            paths = writer.paths_for(plan.sample_id, plan.split)
            artifacts = {
                name: str(path.relative_to(writer.root))
                for name, path in paths.items()
            }
            metadata = build_pilot_metadata(
                plan, profile, geometry, truth_pose, projection, artifacts)
            metadata.update({
                "topics": {
                    "rgb": self._string("rgb_topic"),
                    "depth": self._string("depth_topic"),
                    "camera_info": self._string("color_camera_info_topic"),
                    "camera_frame": self._string("camera_frame"),
                    "world_frame": self._string("world_frame"),
                },
                "synchronization": {
                    "rgb_stamp_sec": stamp_seconds(rgb_message.header.stamp),
                    "depth_stamp_sec": stamp_seconds(depth_message.header.stamp),
                },
            })
            return writer.write_sample(PilotSamplePayload(
                sample_id=plan.sample_id,
                split=plan.split,
                seed=plan.scene_seed,
                scene_group_id=f"scene-{plan.sample_index:06d}",
                rgb_png=rgb_png,
                depth_npy=depth_npy,
                label_line=label,
                metadata=metadata,
                preview_png=preview_png,
            ))

        def run(self):
            if self._string("pilot_profile") != "pilot30_v1":
                raise GenerationError(
                    "PILOT_PROFILE_UNSUPPORTED", self._string("pilot_profile"))
            if self._integer("num_samples") != 1:
                raise GenerationError("PILOT_SINGLE_INDEX_REQUIRED")
            self._preflight()
            vision_share = Path(get_package_share_directory("vision"))
            conveyor_share = Path(get_package_share_directory("conveyor_belt_sim"))
            catalog = load_workpiece_catalog(
                vision_share / "config" / "workpiece_catalog.yaml")
            plans = build_pilot30_plans(self._integer("random_seed"), catalog)
            plan = pilot_plan_for_index(plans, self._integer("start_index"))
            profile = validate_pilot_profile(catalog.get(plan.workpiece_id))
            model_root = conveyor_share / "models"
            geometry = load_visual_representation_geometry(profile, model_root)
            model_path = model_root / profile.gazebo.model / "model.sdf"
            if not model_path.is_file():
                raise GenerationError("PILOT_MODEL_MISSING", str(model_path))
            writer = MultiWorkpieceDatasetWriter(self._string("dataset_root"))
            model_xml = model_path.read_text(encoding="utf-8")
            def operation(attempt_index):
                validate_required_scene_entities(
                    self.get_parameter("required_scene_entities").value,
                    self._query_scene_entity)
                return self._make_pilot_sample(
                    plan, profile, geometry, model_xml, writer, attempt_index)

            def rejected(attempt_index, error):
                self.get_logger().warning(
                    f"{plan.sample_id} attempt {attempt_index + 1} "
                    f"rejected: {error}")

            def prepare_retry():
                wait_for_stable_absence(
                    lambda: self._query_entity(DATASET_TARGET_ENTITY),
                    required_confirmations=10,
                    maximum_checks=50,
                    pause=lambda: time.sleep(0.02))

            return execute_pose_attempts(
                self._integer("maximum_sample_retries"),
                operation, self._cleanup, rejected, prepare_retry)

    return MultiWorkpieceSyntheticGeneratorNode

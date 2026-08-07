"""Dependency-light Pilot30 generation contracts and ROS entry point."""

import math
import random

from vision.mcb_synthetic.labels import serialize_yolo_obb
from vision.mcb_synthetic.types import ScenePose, rotate_point

from .planning import PILOT_BINDINGS


_PILOT_BY_ID = {
    workpiece_id: (class_id, class_name, gazebo_model)
    for workpiece_id, class_id, class_name, gazebo_model in PILOT_BINDINGS
}


class PoseAdmissionError(ValueError):
    """A sample-local pose/projection rejection eligible for pose resampling."""

    def __init__(self, reason, detail=""):
        self.reason = str(reason)
        self.detail = str(detail)
        super().__init__(
            self.reason if not self.detail else f"{self.reason}: {self.detail}")


def validate_pilot_profile(profile):
    """Return only an exact approved physical-product Pilot binding."""
    expected = _PILOT_BY_ID.get(profile.workpiece_id)
    compatible = (
        expected is not None
        and profile.profile_role == "physical_product"
        and (profile.class_id, profile.class_name, profile.gazebo.model) == expected
    )
    if not compatible:
        raise ValueError(f"PILOT_PROFILE_INCOMPATIBLE: {profile.workpiece_id}")
    return profile


def _tilt_for_plan(plan, rng):
    maximum = math.radians(6.0)
    if plan.pose_mode == "upright":
        return 0.0, 0.0
    magnitude = rng.uniform(math.radians(2.0), maximum)
    signed = magnitude if rng.randrange(2) else -magnitude
    if plan.pose_mode == "tilt_x":
        return signed, 0.0
    if plan.pose_mode == "tilt_y":
        return 0.0, signed
    raise ValueError(f"PILOT_POSE_MODE_INVALID: {plan.pose_mode}")


def sample_scene_pose(
    plan, geometry, center_x, center_y, x_half_range, y_half_range,
    working_plane_z, plane_clearance_m, attempt_index=0,
):
    """Sample one deterministic, bounded and plane-safe Pilot scene pose."""
    bounds = tuple(float(value) for value in (x_half_range, y_half_range, plane_clearance_m))
    if not all(math.isfinite(value) and value >= 0.0 for value in bounds):
        raise ValueError("PILOT_POSE_BOUND_INVALID")
    attempt_index = int(attempt_index)
    if attempt_index < 0:
        raise ValueError("PILOT_ATTEMPT_INDEX_INVALID")
    seed = int(plan.scene_seed) + attempt_index * 1000003
    rng = random.Random(seed)
    roll, pitch = _tilt_for_plan(plan, rng)
    yaw = rng.uniform(-math.pi, math.pi)
    orientation = ScenePose.from_rpy((0.0, 0.0, 0.0), roll, pitch, yaw)
    lowest_rotated_z = min(
        rotate_point(corner, orientation.quaternion_world)[2]
        for corner in geometry.local_corners_8
    )
    position = (
        float(center_x) + rng.uniform(-bounds[0], bounds[0]),
        float(center_y) + rng.uniform(-bounds[1], bounds[1]),
        float(working_plane_z) + bounds[2] - lowest_rotated_z,
    )
    return ScenePose.from_rpy(position, roll, pitch, yaw)


def validate_single_target_projection(projection, minimum_area_px):
    """Fail closed unless the target OBB is fully visible and large enough."""
    if not projection.fully_inside_image:
        raise PoseAdmissionError("TARGET_OUT_OF_VIEW")
    area = float(projection.projected_area_px)
    threshold = float(minimum_area_px)
    if not math.isfinite(area) or not math.isfinite(threshold) or threshold < 0.0:
        raise ValueError("TARGET_PROJECTION_INVALID")
    if area < threshold:
        raise PoseAdmissionError("TARGET_PROJECTION_TOO_SMALL")
    return projection


def serialize_single_target_label(profile, projection):
    """Serialize exactly one YOLO OBB using the validated Profile class."""
    validate_pilot_profile(profile)
    return serialize_yolo_obb(profile.class_id, projection.obb_corners_normalized)


def main(args=None):
    """Start the middleware-facing generator while keeping imports ROS-lazy."""
    try:
        import rclpy
    except ImportError as exc:  # pragma: no cover - depends on ROS installation
        raise RuntimeError("ROS 2 is required for multi-workpiece generation") from exc
    from rclpy.executors import MultiThreadedExecutor
    import threading
    from .ros_generator import create_multi_workpiece_generator_node_class

    rclpy.init(args=args)
    node = create_multi_workpiece_generator_node_class()()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    exit_code = 0
    try:
        node.run()
    except (RuntimeError, ValueError, TimeoutError, KeyboardInterrupt) as exc:
        node.get_logger().error(str(exc))
        exit_code = 1
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if exit_code:
        raise SystemExit(exit_code)

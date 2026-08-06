"""Geometric Robotiq opening/contact feasibility without commanding it."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GripperConfig:
    max_opening_m: float
    min_opening_m: float
    opening_safety_margin_m: float
    finger_pad_length_m: float
    minimum_contact_height_m: float
    minimum_effective_width_m: float = 0.005

    def __post_init__(self):
        numeric = (
            self.max_opening_m,
            self.min_opening_m,
            self.opening_safety_margin_m,
            self.finger_pad_length_m,
            self.minimum_contact_height_m,
            self.minimum_effective_width_m,
        )
        if not all(math.isfinite(float(value)) for value in numeric):
            raise ValueError('gripper configuration must be finite')
        if self.max_opening_m <= 0.0:
            raise ValueError('max_opening_m must be positive')
        if self.min_opening_m < 0.0 or self.min_opening_m >= self.max_opening_m:
            raise ValueError('min_opening_m must be within the opening range')
        if self.opening_safety_margin_m < 0.0:
            raise ValueError('opening safety margin must be nonnegative')
        if self.finger_pad_length_m <= 0.0:
            raise ValueError('finger pad length must be positive')
        if self.minimum_contact_height_m <= 0.0:
            raise ValueError('minimum contact height must be positive')
        if self.minimum_effective_width_m <= 0.0:
            raise ValueError('minimum effective width must be positive')


@dataclass(frozen=True)
class AxisFeasibility:
    feasible: bool
    required_width_m: float
    contact_width_m: float
    opening_margin_m: float
    clearance_score: float
    reason: str


@dataclass(frozen=True)
class GraspAnalysis:
    feasible: bool
    reason: str
    short_side: AxisFeasibility
    long_side: AxisFeasibility


def _failed_axis(reason='MEASUREMENT_INVALID'):
    return AxisFeasibility(False, 0.0, 0.0, 0.0, 0.0, reason)


def _check_axis(object_width_m: float, config: GripperConfig) -> AxisFeasibility:
    required = object_width_m + 2.0 * config.opening_safety_margin_m
    margin = config.max_opening_m - required
    if object_width_m < config.minimum_effective_width_m or required < config.min_opening_m:
        return AxisFeasibility(False, required, object_width_m, margin, 0.0, 'OBJECT_TOO_THIN')
    if required > config.max_opening_m + 1e-12:
        return AxisFeasibility(False, required, object_width_m, margin, 0.0, 'OBJECT_TOO_WIDE')
    usable_span = max(config.max_opening_m - config.min_opening_m, 1e-9)
    clearance = max(0.0, min(1.0, margin / usable_span * 2.0))
    return AxisFeasibility(True, required, object_width_m, margin, clearance, 'OK')


def analyze_grasp_feasibility(config: GripperConfig, **values) -> GraspAnalysis:
    """Apply global quality gates, then independently check both closing axes."""

    gates = (
        ('tf_valid', 'TF_UNAVAILABLE'),
        ('depth_valid', 'DEPTH_INVALID'),
        ('inside_pickup_roi', 'OUTSIDE_PICKUP_ROI'),
        ('approach_clear', 'APPROACH_BLOCKED'),
        ('measurement_valid', 'MEASUREMENT_INVALID'),
        ('dimension_valid', 'DIMENSION_INVALID'),
        ('orientation_valid', 'ORIENTATION_INVALID'),
        ('normal_valid', 'NORMAL_INVALID'),
    )
    for key, reason in gates:
        if not bool(values.get(key, False)):
            failed = _failed_axis(reason)
            return GraspAnalysis(False, reason, failed, failed)
    if int(values['point_count']) < int(values['minimum_valid_points']):
        failed = _failed_axis('INSUFFICIENT_DEPTH_POINTS')
        return GraspAnalysis(False, 'INSUFFICIENT_DEPTH_POINTS', failed, failed)
    if float(values['detection_confidence']) < float(values['minimum_detection_confidence']):
        failed = _failed_axis('LOW_CONFIDENCE')
        return GraspAnalysis(False, 'LOW_CONFIDENCE', failed, failed)
    if float(values['measurement_score']) < float(values['minimum_measurement_score']):
        failed = _failed_axis('LOW_MEASUREMENT_QUALITY')
        return GraspAnalysis(False, 'LOW_MEASUREMENT_QUALITY', failed, failed)
    if float(values['height_m']) < config.minimum_contact_height_m:
        failed = _failed_axis('INSUFFICIENT_CONTACT_HEIGHT')
        return GraspAnalysis(False, 'INSUFFICIENT_CONTACT_HEIGHT', failed, failed)
    if config.finger_pad_length_m < config.minimum_contact_height_m:
        failed = _failed_axis('GRIPPER_CONTACT_GEOMETRY_INVALID')
        return GraspAnalysis(False, 'GRIPPER_CONTACT_GEOMETRY_INVALID', failed, failed)
    if float(values.get('occlusion_score', 0.0)) < 0.25:
        failed = _failed_axis('SEVERE_OCCLUSION')
        return GraspAnalysis(False, 'SEVERE_OCCLUSION', failed, failed)

    short_side = _check_axis(float(values['width_m']), config)
    long_side = _check_axis(float(values['length_m']), config)
    if not bool(values.get('long_side_safe', True)):
        long_side = AxisFeasibility(
            False,
            long_side.required_width_m,
            long_side.contact_width_m,
            long_side.opening_margin_m,
            0.0,
            'LONG_SIDE_STRUCTURE_UNSAFE',
        )
    feasible = short_side.feasible or long_side.feasible
    reason = 'OK' if feasible else (
        short_side.reason if short_side.reason == long_side.reason
        else 'NO_FEASIBLE_CLOSING_AXIS'
    )
    return GraspAnalysis(feasible, reason, short_side, long_side)

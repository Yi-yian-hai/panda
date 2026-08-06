"""Pure policies for translating V2 MCB outputs into task-level records."""

from dataclasses import dataclass
import math


def _finite_tuple(values, length, name):
    result = tuple(float(value) for value in values)
    if len(result) != length or not all(math.isfinite(value) for value in result):
        raise ValueError('{0} must contain {1} finite values'.format(name, length))
    return result


def unit_vector(values, name='vector'):
    values = _finite_tuple(values, 3, name)
    norm = math.sqrt(sum(value * value for value in values))
    if norm <= 1e-12:
        raise ValueError('{0} norm must be positive'.format(name))
    return tuple(value / norm for value in values)


def _pose(value, name):
    if len(value) != 2:
        raise ValueError('{0} must contain position and quaternion'.format(name))
    position = _finite_tuple(value[0], 3, name + ' position')
    orientation = _finite_tuple(value[1], 4, name + ' orientation')
    if sum(component * component for component in orientation) <= 1e-12:
        raise ValueError('{0} quaternion norm must be positive'.format(name))
    return position, orientation


@dataclass(frozen=True)
class ObservationSnapshot:
    stamp_sec: float
    frame_id: str
    detected: bool
    orientation_valid: bool
    measurement_valid: bool
    confidence: float
    pose: tuple
    size_m: tuple
    long_axis: tuple
    short_axis: tuple
    surface_normal: tuple
    distance_m: float
    measurement_quality: float
    status_reasons: tuple = ()

    def __post_init__(self):
        scalars = (self.stamp_sec, self.confidence, self.distance_m, self.measurement_quality)
        if not all(math.isfinite(float(value)) for value in scalars):
            raise ValueError('observation scalar fields must be finite')
        if not str(self.frame_id):
            raise ValueError('frame_id must not be empty')
        _pose(self.pose, 'observation pose')
        _finite_tuple(self.size_m, 3, 'size_m')
        for name in ('long_axis', 'short_axis', 'surface_normal'):
            _finite_tuple(getattr(self, name), 3, name)


@dataclass(frozen=True)
class CandidateSnapshot:
    candidate_id: str
    grasp_type: str
    pregrasp_pose: tuple
    grasp_pose: tuple
    retreat_pose: tuple
    approach_vector: tuple
    closing_axis: tuple
    contact_points: tuple
    required_opening_m: float
    score: float
    geometric_feasible: bool
    feasibility_reason: str
    constraints: tuple = ()

    def __post_init__(self):
        for name in ('pregrasp_pose', 'grasp_pose', 'retreat_pose'):
            _pose(getattr(self, name), name)
        for name in ('approach_vector', 'closing_axis'):
            _finite_tuple(getattr(self, name), 3, name)
        contacts = tuple(_finite_tuple(point, 3, 'contact point') for point in self.contact_points)
        if len(contacts) != 2:
            raise ValueError('contact_points must contain exactly two points')
        if not math.isfinite(float(self.required_opening_m)) or self.required_opening_m < 0.0:
            raise ValueError('required_opening_m must be nonnegative metres')
        if not math.isfinite(float(self.score)):
            raise ValueError('score must be finite')


@dataclass(frozen=True)
class BridgeRecords:
    observation: dict
    candidates: tuple


def build_invalid_detection_records(stamp_sec, task_frame, reason='NO_DETECTION'):
    """Build an invalid task-frame observation without requiring a 3D TF."""

    snapshot = ObservationSnapshot(
        stamp_sec=float(stamp_sec), frame_id=str(task_frame),
        detected=False, orientation_valid=False, measurement_valid=False,
        confidence=0.0,
        pose=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        size_m=(0.0, 0.0, 0.0),
        long_axis=(1.0, 0.0, 0.0), short_axis=(0.0, 1.0, 0.0),
        surface_normal=(0.0, 0.0, 1.0),
        distance_m=0.0, measurement_quality=0.0,
        status_reasons=(str(reason),),
    )
    return build_bridge_records(
        snapshot, (), float(stamp_sec), 1.0, str(task_frame),
        transform_available=True,
    )


def build_bridge_records(
    snapshot, candidates, now_sec, maximum_age_sec, task_frame,
    transform_available=True,
):
    """Apply freshness/frame safety policy to already transformed snapshots."""

    now_sec = float(now_sec)
    maximum_age_sec = float(maximum_age_sec)
    if maximum_age_sec <= 0.0 or not math.isfinite(maximum_age_sec):
        raise ValueError('maximum_age_sec must be positive')
    if not str(task_frame):
        raise ValueError('task_frame must not be empty')

    reasons = list(str(reason) for reason in snapshot.status_reasons)
    valid = bool(snapshot.measurement_valid)
    age = now_sec - float(snapshot.stamp_sec)
    if age > maximum_age_sec or age < -maximum_age_sec:
        valid = False
        reasons.append('STALE_OBSERVATION' if age >= 0.0 else 'TIMESTAMP_IN_FUTURE')
    if snapshot.frame_id != task_frame and not transform_available:
        valid = False
        reasons.append('TF_UNAVAILABLE')
    if not snapshot.detected:
        valid = False
        if 'NO_DETECTION' not in reasons:
            reasons.append('NO_DETECTION')

    axes = {}
    for name in ('long_axis', 'short_axis', 'surface_normal'):
        try:
            axes[name] = unit_vector(getattr(snapshot, name), name)
        except ValueError:
            axes[name] = (0.0, 0.0, 0.0)
            valid = False
            reasons.append(name.upper() + '_INVALID')

    observation = {
        'stamp_sec': float(snapshot.stamp_sec),
        'frame_id': str(task_frame),
        'detected': bool(snapshot.detected),
        'orientation_valid': bool(snapshot.orientation_valid),
        'measurement_valid': valid,
        'confidence': float(snapshot.confidence),
        'pose': snapshot.pose,
        'size_m': tuple(float(value) for value in snapshot.size_m),
        **axes,
        'distance_m': float(snapshot.distance_m),
        'measurement_quality': float(snapshot.measurement_quality),
        'status_reasons': tuple(dict.fromkeys(reasons)),
    }
    converted = []
    if valid:
        for item in candidates:
            converted.append({
                'stamp_sec': float(snapshot.stamp_sec),
                'frame_id': str(task_frame),
                'candidate_id': str(item.candidate_id),
                'grasp_type': str(item.grasp_type),
                'pregrasp_pose': item.pregrasp_pose,
                'grasp_pose': item.grasp_pose,
                'retreat_pose': item.retreat_pose,
                'approach_vector': unit_vector(item.approach_vector, 'approach_vector'),
                'closing_axis': unit_vector(item.closing_axis, 'closing_axis'),
                'contact_points': tuple(item.contact_points),
                'required_opening_m': float(item.required_opening_m),
                'score': float(item.score),
                'geometric_feasible': bool(item.geometric_feasible),
                'ik_checked': False,
                'collision_checked': False,
                'feasibility_reason': str(item.feasibility_reason),
                'constraints': tuple(item.constraints),
            })
    return BridgeRecords(observation=observation, candidates=tuple(converted))

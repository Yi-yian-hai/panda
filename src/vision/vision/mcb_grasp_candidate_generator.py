"""Generate geometric top-down and angled grasp poses; never execute them."""

from dataclasses import dataclass
import math
from typing import Mapping, Sequence, Tuple


Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


@dataclass(frozen=True)
class CandidateConfig:
    closing_axis: str
    gripper_axis_offset_rad: float
    grasp_center_offset_m: float
    approach_clearance_m: float
    pregrasp_distance_m: float
    retreat_distance_m: float
    angled_grasp_enabled: bool
    angled_grasp_tilts_deg: Sequence[float]
    maximum_tilt_deg: float
    working_plane_z: float
    minimum_clearance_score: float = 0.0
    minimum_surface_normal_alignment: float = 0.70
    max_opening_m: float = 0.085

    def __post_init__(self):
        if self.closing_axis not in ('x', 'y'):
            raise ValueError("closing_axis must be 'x' or 'y'")
        numeric = (
            self.gripper_axis_offset_rad,
            self.grasp_center_offset_m,
            self.approach_clearance_m,
            self.pregrasp_distance_m,
            self.retreat_distance_m,
            self.maximum_tilt_deg,
            self.working_plane_z,
            self.minimum_clearance_score,
            self.minimum_surface_normal_alignment,
            self.max_opening_m,
        )
        if not all(math.isfinite(float(value)) for value in numeric):
            raise ValueError('candidate configuration must be finite')
        if min(
            self.approach_clearance_m,
            self.pregrasp_distance_m,
            self.retreat_distance_m,
        ) < 0.0:
            raise ValueError('candidate distances must be nonnegative')
        if self.pregrasp_distance_m < self.approach_clearance_m:
            raise ValueError('pregrasp distance must reach beyond approach clearance')
        if not 0.0 < self.maximum_tilt_deg < 90.0:
            raise ValueError('maximum tilt must be within (0, 90) degrees')
        if not 0.0 <= self.minimum_clearance_score <= 1.0:
            raise ValueError('minimum clearance score must be within [0, 1]')
        if not 0.0 <= self.minimum_surface_normal_alignment <= 1.0:
            raise ValueError('surface-normal alignment must be within [0, 1]')
        if self.max_opening_m <= 0.0:
            raise ValueError('max opening must be positive')
        if not all(
            math.isfinite(float(value)) and float(value) >= 0.0
            for value in self.angled_grasp_tilts_deg
        ):
            raise ValueError('angled grasp tilts must be finite and nonnegative')


@dataclass(frozen=True)
class SimplePose:
    position: Vector3
    orientation: Quaternion


@dataclass(frozen=True)
class GraspCandidate:
    grasp_type: str
    pregrasp_pose: SimplePose
    approach_clearance_pose: SimplePose
    grasp_pose: SimplePose
    retreat_pose: SimplePose
    recommended_width_m: float
    contact_width_m: float
    closing_axis: str
    approach_vector: Vector3
    retreat_vector: Vector3
    contact_point_left: Vector3
    contact_point_right: Vector3
    contact_axis_world: Vector3
    score: float
    tilt_rad: float
    opening_margin_score: float
    clearance_score: float
    feasible: bool
    reason: str


def _dot(first, second):
    return sum(first[index] * second[index] for index in range(3))


def _cross(first, second):
    return (
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    )


def _normalize(vector):
    norm = math.sqrt(_dot(vector, vector))
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError('cannot normalize invalid vector')
    return tuple(value / norm for value in vector)


def _add(first, second):
    return tuple(first[index] + second[index] for index in range(3))


def _scale(vector, scale):
    return tuple(value * scale for value in vector)


def _rotate_about_axis(vector, axis, angle):
    axis = _normalize(axis)
    cosine, sine = math.cos(angle), math.sin(angle)
    cross = _cross(axis, vector)
    projection = _dot(axis, vector)
    return tuple(
        vector[index] * cosine
        + cross[index] * sine
        + axis[index] * projection * (1.0 - cosine)
        for index in range(3)
    )


def _matrix_to_quaternion(columns) -> Quaternion:
    matrix = [[columns[column][row] for column in range(3)] for row in range(3)]
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0.0:
        root = math.sqrt(trace + 1.0) * 2.0
        quaternion = (
            (matrix[2][1] - matrix[1][2]) / root,
            (matrix[0][2] - matrix[2][0]) / root,
            (matrix[1][0] - matrix[0][1]) / root,
            0.25 * root,
        )
    else:
        index = max(range(3), key=lambda item: matrix[item][item])
        if index == 0:
            root = math.sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2.0
            quaternion = (0.25 * root, (matrix[0][1] + matrix[1][0]) / root, (matrix[0][2] + matrix[2][0]) / root, (matrix[2][1] - matrix[1][2]) / root)
        elif index == 1:
            root = math.sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2.0
            quaternion = ((matrix[0][1] + matrix[1][0]) / root, 0.25 * root, (matrix[1][2] + matrix[2][1]) / root, (matrix[0][2] - matrix[2][0]) / root)
        else:
            root = math.sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2.0
            quaternion = ((matrix[0][2] + matrix[2][0]) / root, (matrix[1][2] + matrix[2][1]) / root, 0.25 * root, (matrix[1][0] - matrix[0][1]) / root)
    norm = math.sqrt(sum(value * value for value in quaternion))
    return tuple(value / norm for value in quaternion)


def _tool_quaternion(closing_vector, approach_vector, closing_axis):
    closing = _normalize(closing_vector)
    tool_z = _normalize(approach_vector)
    closing = _normalize(tuple(
        closing[index] - _dot(closing, tool_z) * tool_z[index]
        for index in range(3)
    ))
    if closing_axis == 'y':
        tool_y = closing
        tool_x = _normalize(_cross(tool_y, tool_z))
    elif closing_axis == 'x':
        tool_x = closing
        tool_y = _normalize(_cross(tool_z, tool_x))
    else:
        raise ValueError("closing_axis must be 'x' or 'y'")
    return _matrix_to_quaternion((tool_x, tool_y, tool_z))


def _candidate(
    side_name,
    center,
    closing_vector,
    contact_width,
    recommended_width,
    tilt_rad,
    opening_margin_score,
    approach_clearance_score,
    detection_confidence,
    measurement_score,
    occlusion_score,
    surface_normal,
    config,
):
    closing = _normalize(closing_vector)
    if config.gripper_axis_offset_rad:
        closing = _rotate_about_axis(closing, (0.0, 0.0, 1.0), config.gripper_axis_offset_rad)
    approach = (0.0, 0.0, -1.0)
    if abs(tilt_rad) > 1e-12:
        # Keep the physical closing/contact axis invariant.  The resulting
        # horizontal approach component is orthogonal to that axis, so the
        # signed candidates approach from the two non-contact sides.
        tilt_axis = closing
        approach = _normalize(_rotate_about_axis(approach, tilt_axis, tilt_rad))
    grasp_position = _add(center, (0.0, 0.0, config.grasp_center_offset_m))
    pregrasp_position = _add(grasp_position, _scale(approach, -config.pregrasp_distance_m))
    clearance_position = _add(
        grasp_position,
        _scale(approach, -config.approach_clearance_m),
    )
    retreat_position = _add(
        grasp_position,
        _scale(approach, -config.retreat_distance_m),
    )
    orientation = _tool_quaternion(closing, approach, config.closing_axis)
    contact_left = _add(center, _scale(closing_vector, contact_width / 2.0))
    contact_right = _add(center, _scale(closing_vector, -contact_width / 2.0))
    if abs(tilt_rad) <= 1e-12:
        grasp_type = 'top_down_{0}_side'.format(side_name)
    else:
        sign = 'positive' if tilt_rad > 0.0 else 'negative'
        degrees = int(round(abs(math.degrees(tilt_rad))))
        grasp_type = 'angled_{0}_side_{1}_{2}deg'.format(side_name, sign, degrees)
    finite = all(
        math.isfinite(value)
        for value in (
            grasp_position + pregrasp_position + clearance_position
            + retreat_position + orientation
        )
    )
    above_plane = min(
        grasp_position[2],
        pregrasp_position[2],
        clearance_position[2],
        retreat_position[2],
    ) > config.working_plane_z
    downward = approach[2] < -1e-6
    normal_alignment = _dot(_scale(approach, -1.0), _normalize(surface_normal))
    normal_valid = normal_alignment >= config.minimum_surface_normal_alignment
    offset_valid = not (
        abs(tilt_rad) > 1e-12
        and abs(config.gripper_axis_offset_rad) > 1e-12
    )
    clearance_valid = (
        approach_clearance_score >= config.minimum_clearance_score
    )
    feasible = (
        finite and above_plane and downward and clearance_valid
        and normal_valid and offset_valid
    )
    if not finite:
        reason = 'POSE_CONTAINS_NAN'
    elif not above_plane or not downward:
        reason = 'APPROACH_INTERSECTS_WORKING_PLANE'
    elif not clearance_valid:
        reason = 'APPROACH_BLOCKED'
    elif not normal_valid:
        reason = 'SURFACE_NORMAL_CONSTRAINT'
    elif not offset_valid:
        reason = 'ANGLED_AXIS_OFFSET_UNCALIBRATED'
    else:
        reason = 'OK'
    short_bonus = 0.08 if side_name == 'short' else 0.0
    tilt_penalty = abs(tilt_rad) / max(math.radians(config.maximum_tilt_deg), 1e-9) * 0.08
    score = max(0.0, min(1.0,
        0.24 * detection_confidence
        + 0.28 * measurement_score
        + 0.10 * opening_margin_score
        + 0.08 * approach_clearance_score
        + 0.12 * occlusion_score
        + 0.10 * max(0.0, 1.0 - recommended_width / config.max_opening_m)
        + short_bonus
        + 0.04 * max(0.0, normal_alignment)
        - tilt_penalty
    )) if feasible else 0.0
    return GraspCandidate(
        grasp_type=grasp_type,
        pregrasp_pose=SimplePose(pregrasp_position, orientation),
        approach_clearance_pose=SimplePose(clearance_position, orientation),
        grasp_pose=SimplePose(grasp_position, orientation),
        retreat_pose=SimplePose(retreat_position, orientation),
        recommended_width_m=recommended_width,
        contact_width_m=contact_width,
        closing_axis=config.closing_axis,
        approach_vector=approach,
        retreat_vector=_scale(approach, -1.0),
        contact_point_left=contact_left,
        contact_point_right=contact_right,
        contact_axis_world=_normalize(closing_vector),
        score=score,
        tilt_rad=tilt_rad,
        opening_margin_score=opening_margin_score,
        clearance_score=approach_clearance_score,
        feasible=feasible,
        reason=reason,
    )


def generate_grasp_candidates(
    *, center_world, long_axis_world, short_axis_world, surface_normal_world,
    length_m, width_m, height_m, short_feasible, short_required_width_m,
    long_feasible, long_required_width_m, detection_confidence,
    measurement_score, occlusion_score, short_clearance_score,
    long_clearance_score, config: CandidateConfig,
    clearance_overrides: Mapping[str, float] = None,
):
    """Return all geometrically valid candidates, retaining both grasp families."""

    del height_m  # retained in the stable public interface
    definitions = []
    if short_feasible:
        definitions.append(('short', short_axis_world, width_m, short_required_width_m, short_clearance_score))
    if long_feasible:
        definitions.append(('long', long_axis_world, length_m, long_required_width_m, long_clearance_score))
    candidates = []
    overrides = clearance_overrides or {}
    for side_name, axis, contact_width, recommended_width, base_clearance in definitions:
        top_name = 'top_down_{0}_side'.format(side_name)
        candidates.append(_candidate(
            side_name, center_world, axis, contact_width, recommended_width, 0.0,
            base_clearance, float(overrides.get(top_name, 1.0)),
            detection_confidence,
            measurement_score, occlusion_score, surface_normal_world, config,
        ))
        if not config.angled_grasp_enabled:
            continue
        for tilt_degrees in config.angled_grasp_tilts_deg:
            tilt_degrees = abs(float(tilt_degrees))
            if tilt_degrees <= 0.0 or tilt_degrees > config.maximum_tilt_deg:
                continue
            for sign in (1.0, -1.0):
                tilt = math.radians(tilt_degrees) * sign
                signed_name = 'angled_{0}_side_{1}_{2}deg'.format(
                    side_name, 'positive' if sign > 0 else 'negative', int(round(tilt_degrees))
                )
                candidates.append(_candidate(
                    side_name, center_world, axis, contact_width, recommended_width,
                    tilt, base_clearance,
                    float(overrides.get(signed_name, 1.0)),
                    detection_confidence, measurement_score, occlusion_score,
                    surface_normal_world, config,
                ))
    return tuple(candidates)


def select_recommended_candidate(candidates):
    """Return the highest-scoring feasible candidate, or ``None``."""

    feasible = [candidate for candidate in candidates if candidate.feasible]
    return max(feasible, key=lambda candidate: candidate.score) if feasible else None

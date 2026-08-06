"""Visible-surface OBB, axes, dimensions, and normal estimation."""

from dataclasses import dataclass
import math
from statistics import median
from typing import Sequence, Tuple


Point3 = Tuple[float, float, float]


@dataclass(frozen=True)
class EstimatorConfig:
    working_plane_z: float
    minimum_object_height: float
    maximum_object_height: float
    minimum_valid_points: int
    maximum_depth_std_m: float = 0.05
    minimum_axis_ratio: float = 1.15

    def __post_init__(self):
        numeric = (
            self.working_plane_z,
            self.minimum_object_height,
            self.maximum_object_height,
            self.maximum_depth_std_m,
            self.minimum_axis_ratio,
        )
        if not all(math.isfinite(float(value)) for value in numeric):
            raise ValueError('estimator configuration must be finite')
        if self.minimum_object_height <= 0.0:
            raise ValueError('minimum_object_height must be positive')
        if self.maximum_object_height < self.minimum_object_height:
            raise ValueError('maximum_object_height must not be smaller than minimum')
        if self.minimum_valid_points < 1:
            raise ValueError('minimum_valid_points must be positive')
        if self.maximum_depth_std_m <= 0.0:
            raise ValueError('maximum_depth_std_m must be positive')
        if self.minimum_axis_ratio <= 1.0:
            raise ValueError('minimum_axis_ratio must exceed one')


@dataclass(frozen=True)
class Measurement3D:
    center_world: Point3 = (0.0, 0.0, 0.0)
    length_m: float = 0.0
    width_m: float = 0.0
    height_m: float = 0.0
    long_axis_world: Point3 = (1.0, 0.0, 0.0)
    short_axis_world: Point3 = (0.0, 1.0, 0.0)
    surface_normal_world: Point3 = (0.0, 0.0, 1.0)
    yaw_world: float = 0.0
    distance_camera_m: float = 0.0
    point_count: int = 0
    valid_depth_ratio: float = 0.0
    depth_std_m: float = 0.0
    detection_confidence: float = 0.0
    dimension_valid: bool = False
    orientation_valid: bool = False
    normal_valid: bool = False
    measurement_valid: bool = False
    measurement_score: float = 0.0
    occlusion_score: float = 0.0
    reason: str = 'MEASUREMENT_INVALID'


def normalize_axis_yaw(angle_rad: float) -> float:
    """Normalize a 180-degree-equivalent world axis to [-pi/2, pi/2)."""

    return (float(angle_rad) + math.pi / 2.0) % math.pi - math.pi / 2.0


def _percentile(values, percentage: float) -> float:
    ordered = sorted(float(value) for value in values)
    if not ordered:
        raise ValueError('percentile requires at least one value')
    position = max(0.0, min(1.0, percentage)) * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def _covariance(points):
    center = tuple(sum(point[index] for point in points) / len(points) for index in range(3))
    matrix = [[0.0] * 3 for _ in range(3)]
    for point in points:
        delta = [point[index] - center[index] for index in range(3)]
        for row in range(3):
            for column in range(3):
                matrix[row][column] += delta[row] * delta[column]
    scale = 1.0 / len(points)
    return [[value * scale for value in row] for row in matrix]


def _jacobi_eigen_symmetric(matrix):
    """Small deterministic Jacobi eigensolver for a real symmetric 3x3."""

    values = [list(row) for row in matrix]
    vectors = [[1.0 if row == column else 0.0 for column in range(3)] for row in range(3)]
    for _ in range(32):
        p, q = max(((0, 1), (0, 2), (1, 2)), key=lambda pair: abs(values[pair[0]][pair[1]]))
        if abs(values[p][q]) < 1e-14:
            break
        angle = 0.5 * math.atan2(2.0 * values[p][q], values[q][q] - values[p][p])
        cosine, sine = math.cos(angle), math.sin(angle)
        for row in range(3):
            if row in (p, q):
                continue
            old_p, old_q = values[row][p], values[row][q]
            values[row][p] = values[p][row] = cosine * old_p - sine * old_q
            values[row][q] = values[q][row] = sine * old_p + cosine * old_q
        app, aqq, apq = values[p][p], values[q][q], values[p][q]
        values[p][p] = cosine * cosine * app - 2.0 * sine * cosine * apq + sine * sine * aqq
        values[q][q] = sine * sine * app + 2.0 * sine * cosine * apq + cosine * cosine * aqq
        values[p][q] = values[q][p] = 0.0
        for row in range(3):
            old_p, old_q = vectors[row][p], vectors[row][q]
            vectors[row][p] = cosine * old_p - sine * old_q
            vectors[row][q] = sine * old_p + cosine * old_q
    eigenpairs = []
    for index in range(3):
        vector = tuple(vectors[row][index] for row in range(3))
        norm = math.sqrt(sum(value * value for value in vector))
        eigenpairs.append((values[index][index], tuple(value / norm for value in vector)))
    return sorted(eigenpairs, key=lambda pair: pair[0])


def _invalid(reason, point_count, valid_depth_ratio, depth_std_m, confidence):
    return Measurement3D(
        point_count=point_count,
        valid_depth_ratio=valid_depth_ratio,
        depth_std_m=depth_std_m,
        detection_confidence=confidence,
        occlusion_score=max(0.0, min(1.0, valid_depth_ratio)),
        reason=reason,
    )


def estimate_visible_object(
    points_world: Sequence[Sequence[float]],
    points_camera: Sequence[Sequence[float]],
    config: EstimatorConfig,
    detection_confidence: float,
    valid_depth_ratio: float,
    depth_std_m: float,
    detection_orientation_valid: bool,
) -> Measurement3D:
    """Estimate the visible OBB; this is not complete hidden-surface geometry."""

    confidence = max(0.0, min(1.0, float(detection_confidence)))
    object_points = [
        tuple(float(value) for value in point[:3])
        for point in points_world
        if all(math.isfinite(float(value)) for value in point[:3])
        and config.working_plane_z + config.minimum_object_height < float(point[2])
        <= config.working_plane_z + config.maximum_object_height
    ]
    point_count = len(object_points)
    if point_count < config.minimum_valid_points:
        return _invalid('INSUFFICIENT_DEPTH_POINTS', point_count, valid_depth_ratio, depth_std_m, confidence)

    center_x = median(point[0] for point in object_points)
    center_y = median(point[1] for point in object_points)
    delta_xy = [(point[0] - center_x, point[1] - center_y) for point in object_points]
    covariance_xx = sum(point[0] * point[0] for point in delta_xy) / point_count
    covariance_yy = sum(point[1] * point[1] for point in delta_xy) / point_count
    covariance_xy = sum(point[0] * point[1] for point in delta_xy) / point_count
    yaw = 0.5 * math.atan2(2.0 * covariance_xy, covariance_xx - covariance_yy)
    yaw = normalize_axis_yaw(yaw)
    long_axis = (math.cos(yaw), math.sin(yaw), 0.0)
    short_axis = (-math.sin(yaw), math.cos(yaw), 0.0)
    long_projections = [point[0] * long_axis[0] + point[1] * long_axis[1] for point in object_points]
    short_projections = [point[0] * short_axis[0] + point[1] * short_axis[1] for point in object_points]
    long_low = _percentile(long_projections, 0.01)
    long_high = _percentile(long_projections, 0.99)
    short_low = _percentile(short_projections, 0.01)
    short_high = _percentile(short_projections, 0.99)
    length_m = long_high - long_low
    width_m = short_high - short_low
    long_midpoint = (long_low + long_high) / 2.0
    short_midpoint = (short_low + short_high) / 2.0
    center_x = (
        long_midpoint * long_axis[0]
        + short_midpoint * short_axis[0]
    )
    center_y = (
        long_midpoint * long_axis[1]
        + short_midpoint * short_axis[1]
    )
    if width_m > length_m:
        length_m, width_m = width_m, length_m
        long_axis, short_axis = short_axis, tuple(-value for value in long_axis)
        yaw = normalize_axis_yaw(math.atan2(long_axis[1], long_axis[0]))
    top_z = _percentile((point[2] for point in object_points), 0.99)
    height_m = top_z - config.working_plane_z
    center_z = config.working_plane_z + height_m / 2.0

    dimension_valid = (
        length_m >= width_m > 0.0
        and config.minimum_object_height <= height_m <= config.maximum_object_height
    )
    axis_ratio = length_m / max(width_m, 1e-12)
    orientation_valid = bool(
        detection_orientation_valid and dimension_valid and axis_ratio >= config.minimum_axis_ratio
    )

    eigenpairs = _jacobi_eigen_symmetric(_covariance(object_points))
    normal = eigenpairs[0][1]
    if normal[2] < 0.0:
        normal = tuple(-value for value in normal)
    normal_separation = eigenpairs[1][0] / max(abs(eigenpairs[0][0]), 1e-12)
    normal_valid = normal[2] >= 0.5 and normal_separation >= 2.0

    camera_distances = [
        math.sqrt(sum(float(value) ** 2 for value in point[:3]))
        for point in points_camera
        if len(point) >= 3 and all(math.isfinite(float(value)) for value in point[:3])
    ]
    distance_camera_m = median(camera_distances) if camera_distances else 0.0
    point_score = min(1.0, point_count / max(float(config.minimum_valid_points * 2), 1.0))
    stability_score = max(0.0, 1.0 - depth_std_m / max(config.maximum_depth_std_m, 1e-9))
    geometry_score = (float(dimension_valid) + float(orientation_valid) + float(normal_valid)) / 3.0
    score = max(0.0, min(1.0,
        0.20 * confidence
        + 0.20 * max(0.0, min(1.0, valid_depth_ratio))
        + 0.20 * point_score
        + 0.15 * stability_score
        + 0.25 * geometry_score
    ))
    if not dimension_valid:
        reason = 'DIMENSION_INVALID'
    elif not orientation_valid:
        reason = 'ORIENTATION_INVALID'
    elif not normal_valid:
        reason = 'NORMAL_INVALID'
    elif depth_std_m > config.maximum_depth_std_m:
        reason = 'DEPTH_UNSTABLE'
    else:
        reason = 'OK'
    measurement_valid = reason == 'OK'
    return Measurement3D(
        center_world=(center_x, center_y, center_z),
        length_m=length_m,
        width_m=width_m,
        height_m=height_m,
        long_axis_world=long_axis,
        short_axis_world=short_axis,
        surface_normal_world=normal,
        yaw_world=yaw,
        distance_camera_m=distance_camera_m,
        point_count=point_count,
        valid_depth_ratio=max(0.0, min(1.0, valid_depth_ratio)),
        depth_std_m=depth_std_m,
        detection_confidence=confidence,
        dimension_valid=dimension_valid,
        orientation_valid=orientation_valid,
        normal_valid=normal_valid,
        measurement_valid=measurement_valid,
        measurement_score=score,
        occlusion_score=max(0.0, min(1.0, valid_depth_ratio)),
        reason=reason,
    )

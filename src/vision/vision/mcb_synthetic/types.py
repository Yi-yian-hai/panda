"""Dependency-light immutable types shared by the synthetic pipeline."""

from dataclasses import dataclass
import itertools
import math
from typing import Tuple


Point2 = Tuple[float, float]
Point3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


def _finite_tuple(values, length, name):
    result = tuple(float(value) for value in values)
    if len(result) != length or not all(math.isfinite(value) for value in result):
        raise ValueError('{0} must contain {1} finite values'.format(name, length))
    return result


def quaternion_from_rpy(roll, pitch, yaw):
    """Return an xyzw quaternion for intrinsic roll, pitch, yaw."""

    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quaternion_matrix(quaternion):
    x, y, z, w = _finite_tuple(quaternion, 4, 'quaternion')
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        raise ValueError('quaternion norm must be positive')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def rotate_point(point, quaternion):
    point = _finite_tuple(point, 3, 'point')
    matrix = quaternion_matrix(quaternion)
    return tuple(sum(matrix[row][col] * point[col] for col in range(3)) for row in range(3))


@dataclass(frozen=True)
class ModelGeometry:
    local_bbox_center_m: Point3
    size_m: Point3
    local_corners_8: Tuple[Point3, ...]
    long_axis_local: Point3
    short_axis_local: Point3
    surface_normal_local: Point3
    model_origin_to_bottom_m: float

    def __post_init__(self):
        center = _finite_tuple(self.local_bbox_center_m, 3, 'local_bbox_center_m')
        size = _finite_tuple(self.size_m, 3, 'size_m')
        corners = tuple(_finite_tuple(point, 3, 'local corner') for point in self.local_corners_8)
        if any(value <= 0.0 for value in size) or len(corners) != 8 or len(set(corners)) != 8:
            raise ValueError('model geometry requires positive size and eight unique corners')
        for name in ('long_axis_local', 'short_axis_local', 'surface_normal_local'):
            _finite_tuple(getattr(self, name), 3, name)
        if not math.isfinite(float(self.model_origin_to_bottom_m)):
            raise ValueError('model_origin_to_bottom_m must be finite')
        object.__setattr__(self, 'local_bbox_center_m', center)
        object.__setattr__(self, 'size_m', size)
        object.__setattr__(self, 'local_corners_8', corners)

    @classmethod
    def from_box(cls, center, size):
        center = _finite_tuple(center, 3, 'center')
        size = _finite_tuple(size, 3, 'size')
        half = tuple(value / 2.0 for value in size)
        corners = tuple(
            tuple(center[index] + sign[index] * half[index] for index in range(3))
            for sign in itertools.product((-1.0, 1.0), repeat=3)
        )
        horizontal = sorted(((size[0], (1.0, 0.0, 0.0)), (size[1], (0.0, 1.0, 0.0))), reverse=True)
        return cls(
            center, size, corners, horizontal[0][1], horizontal[1][1],
            (0.0, 0.0, 1.0), center[2] - size[2] / 2.0,
        )


@dataclass(frozen=True)
class ScenePose:
    position_world: Point3
    quaternion_world: Quaternion
    roll_rad: float
    pitch_rad: float
    yaw_rad: float

    def __post_init__(self):
        object.__setattr__(self, 'position_world', _finite_tuple(self.position_world, 3, 'position_world'))
        quaternion = _finite_tuple(self.quaternion_world, 4, 'quaternion_world')
        if sum(value * value for value in quaternion) <= 1e-12:
            raise ValueError('quaternion_world must have positive norm')
        object.__setattr__(self, 'quaternion_world', quaternion)
        if not all(math.isfinite(float(value)) for value in (self.roll_rad, self.pitch_rad, self.yaw_rad)):
            raise ValueError('roll, pitch, and yaw must be finite')

    @classmethod
    def from_rpy(cls, position_world, roll, pitch, yaw):
        return cls(
            _finite_tuple(position_world, 3, 'position_world'),
            quaternion_from_rpy(float(roll), float(pitch), float(yaw)),
            float(roll), float(pitch), float(yaw),
        )


@dataclass(frozen=True)
class CameraModel:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion_model: str
    camera_frame: str

    def __post_init__(self):
        values = (self.fx, self.fy, self.cx, self.cy)
        if self.width <= 0 or self.height <= 0:
            raise ValueError('camera dimensions must be positive')
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('camera intrinsics must be finite')
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError('camera focal lengths must be positive')
        if not str(self.camera_frame):
            raise ValueError('camera_frame must not be empty')


@dataclass(frozen=True)
class ProjectionResult:
    corners_camera: Tuple[Point3, ...]
    corners_pixel: Tuple[Point2, ...]
    convex_hull_pixel: Tuple[Point2, ...]
    obb_corners_pixel: Tuple[Point2, ...]
    obb_corners_normalized: Tuple[Point2, ...]
    center_pixel: Point2
    long_side_px: float
    short_side_px: float
    angle_rad: float
    fully_inside_image: bool
    projected_area_px: float
    distance_camera_m: float

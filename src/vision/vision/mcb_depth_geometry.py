"""Depth-image conversion and camera geometry for visible MCB points.

All public lengths are metres.  The module deliberately has no ROS or NumPy
import so its geometry contracts can be tested with synthetic list images.
"""

from dataclasses import dataclass
import math
from statistics import median
from typing import Iterable, Sequence, Tuple


Point3 = Tuple[float, float, float]
Matrix3 = Tuple[Point3, Point3, Point3]


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole intrinsics read from a valid ``sensor_msgs/CameraInfo``."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def __post_init__(self):
        if self.fx <= 0.0 or self.fy <= 0.0:
            raise ValueError('camera focal lengths must be positive')
        if self.width <= 0 or self.height <= 0:
            raise ValueError('camera dimensions must be positive')


@dataclass(frozen=True)
class DetectionRegion:
    """A 2D target region; angle is meaningful only for an OBB detection."""

    center_u: float
    center_v: float
    long_side_px: float
    short_side_px: float
    angle_rad: float
    orientation_valid: bool

    def contains(self, u: float, v: float, inner_margin_ratio: float) -> bool:
        if not 0.0 <= inner_margin_ratio < 0.5:
            raise ValueError('inner margin ratio must be in [0, 0.5)')
        if self.long_side_px <= 0.0 or self.short_side_px <= 0.0:
            return False
        angle = self.angle_rad if self.orientation_valid else 0.0
        cosine = math.cos(angle)
        sine = math.sin(angle)
        delta_u = float(u) - self.center_u
        delta_v = float(v) - self.center_v
        local_long = cosine * delta_u + sine * delta_v
        local_short = -sine * delta_u + cosine * delta_v
        scale = 1.0 - 2.0 * inner_margin_ratio
        return (
            abs(local_long) <= self.long_side_px * scale / 2.0
            and abs(local_short) <= self.short_side_px * scale / 2.0
        )


@dataclass(frozen=True)
class PointExtraction:
    """Visible camera points and the quality of their source depth samples."""

    points_camera: Tuple[Point3, ...]
    point_count: int
    sampled_pixel_count: int
    valid_depth_ratio: float
    depth_std_m: float


def _image_dimensions(image) -> Tuple[int, int]:
    shape = getattr(image, 'shape', None)
    if shape is not None and len(shape) >= 2:
        return int(shape[0]), int(shape[1])
    height = len(image)
    width = len(image[0]) if height else 0
    if any(len(row) != width for row in image):
        raise ValueError('depth image rows must have equal width')
    return height, width


def _depth_to_metres(value, encoding: str, depth_scale: float) -> float:
    encoding_upper = str(encoding).upper()
    if encoding_upper == '16UC1':
        return float(value) * float(depth_scale)
    if encoding_upper == '32FC1':
        return float(value)
    raise ValueError('unsupported depth encoding: {0}'.format(encoding))


def depth_image_to_meters(image, encoding: str, depth_scale: float = 0.001):
    """Convert a 2D 16UC1 or 32FC1 depth image to nested metre values."""

    if depth_scale <= 0.0:
        raise ValueError('depth_scale must be positive')
    height, width = _image_dimensions(image)
    return [
        [_depth_to_metres(image[v][u], encoding, depth_scale) for u in range(width)]
        for v in range(height)
    ]


def backproject_pixel(
    u: float,
    v: float,
    depth_m: float,
    intrinsics: CameraIntrinsics,
) -> Point3:
    """Backproject one valid pinhole pixel into the optical camera frame."""

    depth = float(depth_m)
    return (
        (float(u) - intrinsics.cx) * depth / intrinsics.fx,
        (float(v) - intrinsics.cy) * depth / intrinsics.fy,
        depth,
    )


def mad_filter(
    depth_values: Iterable[float],
    min_depth_m: float,
    max_depth_m: float,
    threshold: float,
    absolute_tolerance_m: float = 0.002,
):
    """Remove invalid/range samples and robust median-deviation outliers."""

    if min_depth_m < 0.0 or max_depth_m <= min_depth_m:
        raise ValueError('invalid depth range')
    if threshold <= 0.0:
        raise ValueError('MAD threshold must be positive')
    if absolute_tolerance_m < 0.0:
        raise ValueError('absolute MAD tolerance must be nonnegative')
    valid = [
        float(value)
        for value in depth_values
        if math.isfinite(float(value))
        and float(value) != 0.0
        and min_depth_m <= float(value) <= max_depth_m
    ]
    if not valid:
        return []
    center = median(valid)
    absolute_deviations = [abs(value - center) for value in valid]
    mad = median(absolute_deviations)
    if mad <= 1e-12:
        return [
            value for value in valid
            if abs(value - center) <= absolute_tolerance_m
        ]
    robust_sigma = 1.4826 * mad
    limit = threshold * robust_sigma
    return [value for value in valid if abs(value - center) <= limit]


def extract_camera_points(
    depth_image,
    encoding: str,
    intrinsics: CameraIntrinsics,
    region: DetectionRegion,
    depth_scale: float,
    min_depth_m: float,
    max_depth_m: float,
    sampling_step: int,
    inner_margin_ratio: float,
    mad_threshold: float,
    apply_mad: bool = True,
) -> PointExtraction:
    """Extract robust depth throughout the inner detection region."""

    if sampling_step < 1:
        raise ValueError('sampling_step must be at least one')
    image_height, image_width = _image_dimensions(depth_image)
    if image_width != intrinsics.width or image_height != intrinsics.height:
        raise ValueError('depth image and CameraInfo dimensions differ')

    half_extent = math.hypot(region.long_side_px, region.short_side_px) / 2.0
    u_min = max(0, int(math.floor(region.center_u - half_extent)))
    u_max = min(image_width - 1, int(math.ceil(region.center_u + half_extent)))
    v_min = max(0, int(math.floor(region.center_v - half_extent)))
    v_max = min(image_height - 1, int(math.ceil(region.center_v + half_extent)))

    samples = []
    sampled_pixel_count = 0
    for v in range(v_min, v_max + 1, sampling_step):
        for u in range(u_min, u_max + 1, sampling_step):
            if not region.contains(u, v, inner_margin_ratio):
                continue
            sampled_pixel_count += 1
            depth_m = _depth_to_metres(depth_image[v][u], encoding, depth_scale)
            if (
                math.isfinite(depth_m)
                and depth_m != 0.0
                and min_depth_m <= depth_m <= max_depth_m
            ):
                samples.append((u, v, depth_m))

    filtered_depths = (
        mad_filter(
            (sample[2] for sample in samples),
            min_depth_m,
            max_depth_m,
            mad_threshold,
            absolute_tolerance_m=max(float(depth_scale) * 2.0, 1e-4),
        )
        if apply_mad else [sample[2] for sample in samples]
    )
    allowed = {}
    for value in filtered_depths:
        key = round(value, 12)
        allowed[key] = allowed.get(key, 0) + 1
    filtered_samples = []
    for sample in samples:
        key = round(sample[2], 12)
        if allowed.get(key, 0) > 0:
            filtered_samples.append(sample)
            allowed[key] -= 1

    points = tuple(
        backproject_pixel(u, v, depth_m, intrinsics)
        for u, v, depth_m in filtered_samples
    )
    if filtered_samples:
        mean_depth = sum(sample[2] for sample in filtered_samples) / len(filtered_samples)
        variance = sum(
            (sample[2] - mean_depth) ** 2 for sample in filtered_samples
        ) / len(filtered_samples)
        depth_std_m = math.sqrt(max(0.0, variance))
    else:
        depth_std_m = 0.0
    ratio = len(filtered_samples) / sampled_pixel_count if sampled_pixel_count else 0.0
    return PointExtraction(
        points_camera=points,
        point_count=len(points),
        sampled_pixel_count=sampled_pixel_count,
        valid_depth_ratio=ratio,
        depth_std_m=depth_std_m,
    )


def transform_points(
    points: Iterable[Sequence[float]],
    rotation: Sequence[Sequence[float]],
    translation: Sequence[float],
):
    """Apply ``world_point = rotation * camera_point + translation``."""

    result = []
    for point in points:
        result.append(tuple(
            sum(float(rotation[row][column]) * float(point[column]) for column in range(3))
            + float(translation[row])
            for row in range(3)
        ))
    return result


def quaternion_to_rotation_matrix(quaternion: Sequence[float]) -> Matrix3:
    """Return a normalized 3x3 rotation matrix from ROS xyzw quaternion."""

    x, y, z, w = (float(value) for value in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ValueError('invalid transform quaternion')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)),
        (2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)),
        (2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)),
    )

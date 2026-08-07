"""ROS-independent robust RGB-D workpiece measurement primitives."""

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float; fy: float; cx: float; cy: float
    width: int; height: int; camera_frame: str

    def __post_init__(self):
        if not all(math.isfinite(float(v)) for v in (self.fx, self.fy, self.cx, self.cy)):
            raise ValueError("INVALID_CAMERA_INTRINSICS")
        if self.fx <= 0 or self.fy <= 0 or self.width <= 0 or self.height <= 0:
            raise ValueError("INVALID_CAMERA_INTRINSICS")


@dataclass(frozen=True)
class OrientedBox:
    center_u: float; center_v: float; long_side_px: float; short_side_px: float; angle_rad: float

    def __post_init__(self):
        if not all(math.isfinite(float(v)) for v in (self.center_u, self.center_v, self.long_side_px, self.short_side_px, self.angle_rad)):
            raise ValueError("INVALID_OBB")
        if self.long_side_px <= 0 or self.short_side_px <= 0:
            raise ValueError("INVALID_OBB")


@dataclass(frozen=True)
class MeasurementConfig:
    min_depth_m: float = 0.05
    max_depth_m: float = 5.0
    erosion_pixels: int = 1
    minimum_valid_depth_fraction: float = 0.60
    minimum_filtered_points: int = 16
    minimum_retained_fraction: float = 0.50
    mad_threshold: float = 3.5
    zero_mad_tolerance_m: float = 0.002
    lower_extent_percentile: float = 2.5
    upper_extent_percentile: float = 97.5
    maximum_plane_residual_m: float = 0.008
    minimum_extent_m: float = 0.001
    maximum_extent_m: float = 1.0


@dataclass(frozen=True)
class MeasurementResult:
    valid: bool; failure_reason: str | None
    valid_depth_fraction: float; retained_depth_fraction: float
    sampled_pixel_count: int; valid_depth_count: int; filtered_depth_count: int
    distance_camera_m: float | None; median_depth_z_m: float | None
    long_side_m: float | None; short_side_m: float | None
    height_m: None; estimate_quality: str; camera_frame: str


@dataclass(frozen=True)
class DepthSampleResult:
    valid: bool; failure_reason: str | None
    pixel_u: np.ndarray; pixel_v: np.ndarray; depth_m: np.ndarray
    sampled_pixel_count: int; valid_depth_count: int; filtered_depth_count: int
    valid_depth_fraction: float; retained_depth_fraction: float
    median_depth_z_m: float | None


def depth_to_metres(depth_image: object, encoding: str) -> np.ndarray:
    depth = np.asarray(depth_image)
    if depth.ndim != 2:
        raise ValueError("DEPTH_IMAGE_NOT_2D")
    if encoding == "16UC1":
        if depth.dtype != np.uint16:
            raise ValueError("DEPTH_DTYPE_MISMATCH")
        return depth.astype(np.float32) * np.float32(0.001)
    if encoding == "32FC1":
        if depth.dtype != np.float32:
            raise ValueError("DEPTH_DTYPE_MISMATCH")
        return depth.copy()
    raise ValueError(f"UNSUPPORTED_DEPTH_ENCODING: {encoding}")


def build_eroded_obb_mask(image_shape, obb, erosion_pixels):
    if len(image_shape) != 2 or min(image_shape) <= 0 or erosion_pixels < 0:
        raise ValueError("INVALID_MASK_ARGUMENT")
    c, s = math.cos(obb.angle_rad), math.sin(obb.angle_rad)
    long_axis = np.array([c, s]) * obb.long_side_px / 2
    short_axis = np.array([-s, c]) * obb.short_side_px / 2
    center = np.array([obb.center_u, obb.center_v])
    corners = np.array([center-long_axis-short_axis, center+long_axis-short_axis,
                        center+long_axis+short_axis, center-long_axis+short_axis])
    mask = np.zeros(image_shape, dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.rint(corners).astype(np.int32), 1)
    if erosion_pixels:
        size = 2 * erosion_pixels + 1
        mask = cv2.erode(mask, np.ones((size, size), np.uint8))
    result = mask.astype(bool)
    if not np.any(result):
        raise ValueError("ERODED_OBB_MASK_EMPTY")
    return result


def _invalid(reason, sampled, valid, valid_fraction, retained=0.0):
    empty_f = np.empty(0, dtype=np.float64)
    return DepthSampleResult(False, reason, empty_f, empty_f, empty_f, sampled,
                             valid, 0, valid_fraction, retained, None)


def select_robust_depth_samples(depth_m, mask, config):
    depth = np.asarray(depth_m)
    mask = np.asarray(mask, dtype=bool)
    if depth.ndim != 2 or depth.shape != mask.shape:
        raise ValueError("DEPTH_MASK_SHAPE_MISMATCH")
    v_all, u_all = np.nonzero(mask)
    sampled = len(u_all)
    values = depth[v_all, u_all].astype(np.float64)
    valid_mask = (np.isfinite(values) & (values > 0) &
                  (values >= config.min_depth_m) & (values <= config.max_depth_m))
    valid_count = int(np.count_nonzero(valid_mask))
    valid_fraction = valid_count / sampled if sampled else 0.0
    if valid_fraction < config.minimum_valid_depth_fraction:
        return _invalid("INSUFFICIENT_VALID_DEPTH_FRACTION", sampled, valid_count, valid_fraction)
    values = values[valid_mask]; u = u_all[valid_mask]; v = v_all[valid_mask]
    median = float(np.median(values)); mad = float(np.median(np.abs(values - median)))
    tolerance = config.zero_mad_tolerance_m if mad <= 1e-12 else config.mad_threshold * 1.4826 * mad
    retained_mask = np.abs(values - median) <= tolerance
    retained = int(np.count_nonzero(retained_mask)); retained_fraction = retained / valid_count
    if retained < config.minimum_filtered_points:
        return _invalid("INSUFFICIENT_FILTERED_DEPTH_POINTS", sampled, valid_count, valid_fraction, retained_fraction)
    if retained_fraction < config.minimum_retained_fraction:
        return _invalid("INSUFFICIENT_RETAINED_DEPTH_FRACTION", sampled, valid_count, valid_fraction, retained_fraction)
    values = values[retained_mask]; u = u[retained_mask]; v = v[retained_mask]
    return DepthSampleResult(True, None, u.astype(np.float64), v.astype(np.float64), values,
                             sampled, valid_count, retained, valid_fraction,
                             retained_fraction, float(np.median(values)))


def backproject_pixels(u, v, depth_m, intrinsics):
    u = np.asarray(u, dtype=np.float64)
    v = np.asarray(v, dtype=np.float64)
    depth = np.asarray(depth_m, dtype=np.float64)
    if u.ndim != 1 or u.shape != v.shape or u.shape != depth.shape:
        raise ValueError("BACKPROJECTION_SHAPE_MISMATCH")
    if not (np.all(np.isfinite(u)) and np.all(np.isfinite(v)) and
            np.all(np.isfinite(depth)) and np.all(depth > 0)):
        raise ValueError("BACKPROJECTION_INPUT_INVALID")
    x = (u - intrinsics.cx) * depth / intrinsics.fx
    y = (v - intrinsics.cy) * depth / intrinsics.fy
    return np.column_stack((x, y, depth))


def _measurement_invalid(reason, samples, camera_frame):
    return MeasurementResult(
        False, reason, samples.valid_depth_fraction, samples.retained_depth_fraction,
        samples.sampled_pixel_count, samples.valid_depth_count, samples.filtered_depth_count,
        None, None, None, None, None, "insufficient_view_geometry", camera_frame)


def measure_workpiece_rgbd(depth_image, encoding, intrinsics, obb,
                           config=MeasurementConfig()):
    depth = depth_to_metres(depth_image, encoding)
    if depth.shape != (intrinsics.height, intrinsics.width):
        raise ValueError("DEPTH_CAMERA_DIMENSION_MISMATCH")
    mask = build_eroded_obb_mask(depth.shape, obb, config.erosion_pixels)
    samples = select_robust_depth_samples(depth, mask, config)
    if not samples.valid:
        return _measurement_invalid(samples.failure_reason, samples, intrinsics.camera_frame)
    points = backproject_pixels(samples.pixel_u, samples.pixel_v, samples.depth_m, intrinsics)
    center = np.mean(points, axis=0)
    centered = points - center
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1]
    residual = np.abs(centered @ normal)
    if float(np.percentile(residual, config.upper_extent_percentile)) > config.maximum_plane_residual_m:
        return _measurement_invalid("NONPLANAR_VISIBLE_SURFACE", samples, intrinsics.camera_frame)
    tangent = np.array([math.cos(obb.angle_rad) / intrinsics.fx,
                        math.sin(obb.angle_rad) / intrinsics.fy, 0.0])
    tangent = tangent - np.dot(tangent, normal) * normal
    tangent_norm = np.linalg.norm(tangent)
    if not math.isfinite(float(tangent_norm)) or tangent_norm <= 1e-12:
        return _measurement_invalid("PLANAR_AXIS_DEGENERATE", samples, intrinsics.camera_frame)
    long_axis = tangent / tangent_norm
    short_axis = np.cross(normal, long_axis)
    short_axis /= np.linalg.norm(short_axis)
    extents = []
    for axis in (long_axis, short_axis):
        projected = centered @ axis
        extents.append(float(np.percentile(projected, config.upper_extent_percentile) -
                             np.percentile(projected, config.lower_extent_percentile)))
    long_side, short_side = sorted(extents, reverse=True)
    if (not all(math.isfinite(v) for v in (long_side, short_side)) or
            short_side < config.minimum_extent_m or
            long_side > config.maximum_extent_m):
        return _measurement_invalid("PLANAR_EXTENT_OUT_OF_RANGE", samples, intrinsics.camera_frame)
    distance = float(np.median(np.linalg.norm(points, axis=1)))
    return MeasurementResult(
        True, None, samples.valid_depth_fraction, samples.retained_depth_fraction,
        samples.sampled_pixel_count, samples.valid_depth_count, samples.filtered_depth_count,
        distance, samples.median_depth_z_m, long_side, short_side, None,
        "rgbd_planar_estimate", intrinsics.camera_frame)

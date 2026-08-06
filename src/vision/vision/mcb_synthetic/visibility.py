"""Depth-based visibility measurements for MCB V3 samples."""

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class VisibilityResult:
    """Measured target visibility inside its projected polygon."""

    valid_depth_fraction: float
    measured_visible_fraction: float
    baseline_valid_pixels: int
    visible_pixels: int
    accepted_depth_support: bool



def depth_array_to_metres(depth_array, encoding):
    # Convert raw ROS depth to an independent float32 metre array.
    array = np.asarray(depth_array)
    if array.ndim != 2:
        raise ValueError(
            "depth image must be two-dimensional"
        )

    normalized_encoding = str(encoding).upper()
    if normalized_encoding == "16UC1":
        if array.dtype != np.dtype("uint16"):
            raise ValueError("DEPTH_DTYPE_MISMATCH")
        return (
            array.astype(np.float32, copy=True)
            * np.float32(0.001)
        )

    if normalized_encoding == "32FC1":
        if array.dtype != np.dtype("float32"):
            raise ValueError("DEPTH_DTYPE_MISMATCH")
        return array.astype(np.float32, copy=True)

    raise ValueError(
        "UNSUPPORTED_DEPTH_ENCODING: "
        + normalized_encoding
    )


def _target_mask(image_shape, polygon_pixel, erosion_pixels):
    if len(image_shape) != 2:
        raise ValueError("depth image must be two-dimensional")

    points = np.asarray(polygon_pixel, dtype=np.float64)
    if points.ndim != 2 or points.shape[0] < 3 or points.shape[1] != 2:
        raise ValueError("polygon must contain at least three 2D points")
    if not np.isfinite(points).all():
        raise ValueError("polygon contains nonfinite coordinates")

    height, width = image_shape
    integer_points = np.rint(points).astype(np.int32)
    integer_points[:, 0] = np.clip(integer_points[:, 0], 0, width - 1)
    integer_points[:, 1] = np.clip(integer_points[:, 1], 0, height - 1)

    mask = np.zeros((height, width), dtype=np.uint8)
    cv2.fillPoly(mask, [integer_points.reshape((-1, 1, 2))], 1)

    erosion = int(erosion_pixels)
    if erosion < 0:
        raise ValueError("erosion_pixels must be nonnegative")
    if erosion:
        kernel_size = 2 * erosion + 1
        kernel = np.ones(
            (kernel_size, kernel_size),
            dtype=np.uint8,
        )
        mask = cv2.erode(mask, kernel, iterations=1)

    if not np.any(mask):
        raise ValueError("target polygon produced an empty mask")
    return mask.astype(bool)


def measure_depth_visibility(
    baseline_depth_m,
    final_depth_m,
    polygon_pixel,
    depth_tolerance_m=0.008,
    minimum_valid_fraction=0.60,
    erosion_pixels=1,
):
    """Compare target-only and final depth frames inside the target mask."""

    baseline = np.asarray(baseline_depth_m)
    final = np.asarray(final_depth_m)

    if baseline.shape != final.shape:
        raise ValueError(
            "baseline and final depth shape must match"
        )
    if baseline.ndim != 2:
        raise ValueError("depth image must be two-dimensional")

    tolerance = float(depth_tolerance_m)
    minimum = float(minimum_valid_fraction)
    if not math.isfinite(tolerance) or tolerance < 0.0:
        raise ValueError(
            "depth_tolerance_m must be finite and nonnegative"
        )
    if (
        not math.isfinite(minimum)
        or minimum < 0.0
        or minimum > 1.0
    ):
        raise ValueError(
            "minimum_valid_fraction must be in [0, 1]"
        )

    mask = _target_mask(
        baseline.shape,
        polygon_pixel,
        erosion_pixels,
    )
    mask_pixels = int(np.count_nonzero(mask))

    baseline_valid = (
        mask
        & np.isfinite(baseline)
        & (baseline > 0.0)
    )
    baseline_valid_pixels = int(
        np.count_nonzero(baseline_valid)
    )
    valid_depth_fraction = (
        baseline_valid_pixels / float(mask_pixels)
    )
    accepted_depth_support = (
        valid_depth_fraction >= minimum
    )

    final_valid = (
        np.isfinite(final)
        & (final > 0.0)
    )
    visible = (
        baseline_valid
        & final_valid
        & (np.abs(final - baseline) <= tolerance)
    )
    visible_pixels = int(np.count_nonzero(visible))
    measured_visible_fraction = (
        visible_pixels / float(baseline_valid_pixels)
        if baseline_valid_pixels
        else 0.0
    )

    return VisibilityResult(
        valid_depth_fraction=valid_depth_fraction,
        measured_visible_fraction=(
            measured_visible_fraction
        ),
        baseline_valid_pixels=baseline_valid_pixels,
        visible_pixels=visible_pixels,
        accepted_depth_support=accepted_depth_support,
    )


def validate_extreme_occlusion(
    occluder_count,
    geometric_coverage_fraction,
    visibility,
    minimum_occluders=2,
    minimum_geometric_coverage=0.90,
    maximum_visible_fraction=0.15,
):
    """Reject a proposed extreme negative unless every gate passes."""

    count = int(occluder_count)
    coverage = float(geometric_coverage_fraction)
    minimum_coverage = float(minimum_geometric_coverage)
    maximum_visibility = float(maximum_visible_fraction)

    if count < int(minimum_occluders):
        raise ValueError("OCCLUDER_COUNT_TOO_SMALL")
    if coverage < minimum_coverage:
        raise ValueError("GEOMETRIC_COVERAGE_TOO_SMALL")
    if not visibility.accepted_depth_support:
        raise ValueError(
            "BASELINE_DEPTH_SUPPORT_TOO_SMALL"
        )
    if (
        visibility.measured_visible_fraction
        >= maximum_visibility
    ):
        raise ValueError("MEASURED_VISIBILITY_TOO_HIGH")

    return None

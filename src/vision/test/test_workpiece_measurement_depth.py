import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.workpiece_measurement import (MeasurementConfig, OrientedBox,
    build_eroded_obb_mask, depth_to_metres, select_robust_depth_samples)


def test_16uc1_converts_millimetres_to_metres():
    depth = np.array([[0, 1000], [2500, 65535]], dtype=np.uint16)
    actual = depth_to_metres(depth, "16UC1")
    assert actual.dtype == np.float32
    np.testing.assert_allclose(actual, [[0.0, 1.0], [2.5, 65.535]], atol=1e-6)


def test_32fc1_returns_independent_metres_copy():
    depth = np.array([[0.5, 1.25]], dtype=np.float32)
    actual = depth_to_metres(depth, "32FC1")
    assert actual is not depth
    np.testing.assert_array_equal(actual, depth)


@pytest.mark.parametrize(("array", "encoding"), [
    (np.ones((2, 2), dtype=np.float32), "16UC1"),
    (np.ones((2, 2), dtype=np.uint16), "32FC1")])
def test_encoding_dtype_mismatch_is_rejected(array, encoding):
    with pytest.raises(ValueError, match="DEPTH_DTYPE_MISMATCH"):
        depth_to_metres(array, encoding)


def test_unsupported_and_non_2d_depth_are_rejected():
    with pytest.raises(ValueError, match="UNSUPPORTED_DEPTH_ENCODING"):
        depth_to_metres(np.ones((2, 2), np.float32), "8UC1")
    with pytest.raises(ValueError, match="DEPTH_IMAGE_NOT_2D"):
        depth_to_metres(np.ones((2, 2, 1), np.float32), "32FC1")


def test_mask_contains_rotated_obb_interior_not_bounding_box_corner():
    mask = build_eroded_obb_mask((21, 21), OrientedBox(10, 10, 12, 4, math.pi/4), 0)
    assert mask[10, 10] and not mask[5, 5]


def test_erosion_reduces_mask_area_and_excess_fails_closed():
    obb = OrientedBox(10, 10, 12, 8, 0)
    assert np.count_nonzero(build_eroded_obb_mask((21, 21), obb, 2)) < np.count_nonzero(build_eroded_obb_mask((21, 21), obb, 0))
    with pytest.raises(ValueError, match="ERODED_OBB_MASK_EMPTY"):
        build_eroded_obb_mask((11, 11), OrientedBox(5, 5, 4, 2, 0), 3)


def test_nan_inf_zero_and_extreme_outlier_are_rejected():
    depth = np.ones((40, 40), dtype=np.float32)
    depth[18, 18] = np.nan; depth[18, 19] = np.inf; depth[19, 18] = 0; depth[19, 19] = 4.5
    mask = build_eroded_obb_mask(depth.shape, OrientedBox(20, 20, 20, 16, 0), 1)
    result = select_robust_depth_samples(depth, mask, MeasurementConfig())
    assert result.valid and result.filtered_depth_count < result.sampled_pixel_count
    assert result.median_depth_z_m == pytest.approx(1.0)


def test_insufficient_valid_depth_fraction_fails_closed():
    depth = np.full((40, 40), np.nan, dtype=np.float32); depth[18:20, 18:20] = 1.0
    mask = build_eroded_obb_mask(depth.shape, OrientedBox(20, 20, 20, 16, 0), 1)
    result = select_robust_depth_samples(depth, mask, MeasurementConfig())
    assert not result.valid and result.failure_reason == "INSUFFICIENT_VALID_DEPTH_FRACTION"
    assert result.filtered_depth_count == 0 and result.median_depth_z_m is None

import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.workpiece_measurement import (CameraIntrinsics, MeasurementConfig,
    OrientedBox, backproject_pixels, measure_workpiece_rgbd)


def camera(fx=500, fy=500):
    return CameraIntrinsics(fx, fy, 320, 240, 640, 480, "camera")


def rectangle_result(long_px=50, short_px=20, angle=0, z=1.0, center=(320, 240), fx=500, fy=500, **config):
    depth = np.zeros((480, 640), np.float32)
    obb = OrientedBox(center[0], center[1], long_px, short_px, angle)
    import cv2
    c, s = math.cos(angle), math.sin(angle)
    la = np.array([c, s])*long_px/2; sa = np.array([-s, c])*short_px/2; ctr=np.array(center)
    corners=np.array([ctr-la-sa,ctr+la-sa,ctr+la+sa,ctr-la+sa])
    cv2.fillConvexPoly(depth, np.rint(corners).astype(np.int32), float(z))
    defaults = dict(erosion_pixels=0, lower_extent_percentile=0, upper_extent_percentile=100)
    defaults.update(config)
    return measure_workpiece_rgbd(depth, "32FC1", camera(fx, fy), obb, MeasurementConfig(**defaults))


def test_backprojection_uses_fx_fy_cx_cy():
    points = backproject_pixels(np.array([420.]), np.array([440.]), np.array([2.]), CameraIntrinsics(500,400,320,240,640,480,"camera"))
    np.testing.assert_allclose(points, [[0.4, 1.0, 2.0]], atol=1e-12)


def test_centered_constant_depth_recovers_camera_distance():
    result = rectangle_result(z=1.25)
    assert result.valid and result.median_depth_z_m == pytest.approx(1.25)
    assert result.distance_camera_m == pytest.approx(1.25, abs=0.003)


def test_distance_is_euclidean_range_not_only_z():
    result = rectangle_result(long_px=10, short_px=8, center=(420,240), z=2.0)
    assert result.distance_camera_m == pytest.approx(math.sqrt(0.4**2+2.0**2), abs=0.01)


def test_known_pixel_span_recovers_metric_planar_size_and_no_height():
    result = rectangle_result()
    assert result.valid
    assert result.long_side_m == pytest.approx(0.100, abs=0.003)
    assert result.short_side_m == pytest.approx(0.040, abs=0.003)
    assert result.height_m is None and result.estimate_quality == "rgbd_planar_estimate"


def test_rotated_anisotropic_camera_uses_both_focal_lengths():
    result = rectangle_result(long_px=60, short_px=20, angle=math.pi/4, fx=600, fy=400)
    assert result.valid and result.long_side_m > result.short_side_m
    assert result.long_side_m != pytest.approx(60/600, abs=0.002)


def test_nonplanar_depth_fails_closed():
    depth = np.zeros((480,640), np.float32)
    depth[230:251,295:346] = np.linspace(0.9,1.1,51, dtype=np.float32)[None,:]
    result = measure_workpiece_rgbd(depth, "32FC1", camera(), OrientedBox(320,240,50,20,0),
        MeasurementConfig(erosion_pixels=0, lower_extent_percentile=0, upper_extent_percentile=100,
                          maximum_plane_residual_m=0.001, mad_threshold=100))
    assert not result.valid and result.failure_reason == "NONPLANAR_VISIBLE_SURFACE"
    assert result.distance_camera_m is None and result.long_side_m is None and result.short_side_m is None and result.height_m is None


def test_degenerate_extent_fails_closed():
    result = rectangle_result(long_px=2, short_px=2, minimum_extent_m=0.02,
                              minimum_filtered_points=1)
    assert not result.valid and result.failure_reason == "PLANAR_EXTENT_OUT_OF_RANGE"

#!/usr/bin/env python3
"""Depth conversion, masking, backprojection, and transform contracts."""

import math
from pathlib import Path
import sys
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_depth_geometry import (  # noqa: E402
    CameraIntrinsics,
    DetectionRegion,
    backproject_pixel,
    depth_image_to_meters,
    extract_camera_points,
    mad_filter,
    transform_points,
)


class TestDepthGeometry(unittest.TestCase):

    def test_16uc1_millimetres_are_scaled_to_metres(self):
        converted = depth_image_to_meters([[1000, 2500]], '16UC1', 0.001)
        self.assertEqual(converted, [[1.0, 2.5]])

    def test_32fc1_metres_are_not_rescaled(self):
        converted = depth_image_to_meters([[1.25, 2.5]], '32FC1', 0.001)
        self.assertEqual(converted, [[1.25, 2.5]])

    def test_unsupported_encoding_is_rejected(self):
        with self.assertRaisesRegex(ValueError, 'unsupported depth encoding'):
            depth_image_to_meters([[1]], 'mono16', 0.001)

    def test_pixel_backprojection_uses_camera_intrinsics(self):
        intrinsics = CameraIntrinsics(500.0, 400.0, 320.0, 240.0, 640, 480)
        point = backproject_pixel(420.0, 440.0, 2.0, intrinsics)
        self.assertEqual(point, (0.4, 1.0, 2.0))

    def test_mad_filter_removes_nonfinite_zero_range_and_outlier_depth(self):
        values = [0.0, float('nan'), float('inf'), 0.05, 1.0, 1.01, 0.99, 4.5, 9.0]
        filtered = mad_filter(values, 0.1, 4.0, 3.5)
        self.assertEqual(filtered, [1.0, 1.01, 0.99])

    def test_zero_mad_keeps_nearby_quantized_surface_samples(self):
        filtered = mad_filter(
            [1.0, 1.0, 1.0, 1.001, 0.999],
            0.1,
            4.0,
            3.5,
            absolute_tolerance_m=0.002,
        )
        self.assertEqual(filtered, [1.0, 1.0, 1.0, 1.001, 0.999])

    def test_extract_uses_region_not_only_center_pixel(self):
        depth = [[1000 for _ in range(8)] for _ in range(8)]
        depth[0][0] = 0
        region = DetectionRegion(4.0, 4.0, 6.0, 4.0, 0.0, False)
        intrinsics = CameraIntrinsics(100.0, 100.0, 4.0, 4.0, 8, 8)
        result = extract_camera_points(
            depth,
            '16UC1',
            intrinsics,
            region,
            depth_scale=0.001,
            min_depth_m=0.1,
            max_depth_m=4.0,
            sampling_step=1,
            inner_margin_ratio=0.0,
            mad_threshold=3.5,
        )
        self.assertGreater(result.point_count, 10)
        self.assertAlmostEqual(result.valid_depth_ratio, 1.0)
        self.assertAlmostEqual(result.depth_std_m, 0.0)

    def test_rigid_transform_rotates_then_translates(self):
        rotation = ((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
        transformed = transform_points([(1.0, 0.0, 2.0)], rotation, (3.0, 4.0, 5.0))
        self.assertEqual(transformed, [(3.0, 5.0, 7.0)])

    def test_rotated_region_excludes_axis_aligned_corner(self):
        region = DetectionRegion(5.0, 5.0, 6.0, 2.0, math.pi / 4.0, True)
        self.assertTrue(region.contains(5.0, 5.0, 0.0))
        self.assertFalse(region.contains(2.0, 2.0, 0.0))


if __name__ == '__main__':
    unittest.main()

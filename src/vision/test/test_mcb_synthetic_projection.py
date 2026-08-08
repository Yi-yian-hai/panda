#!/usr/bin/env python3
"""Phase 1 tests for 3D truth projection and stable image OBBs."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.projection import (  # noqa: E402
    convex_hull,
    polygon_signed_area,
    project_model_geometry,
    transform_points,
)
from vision.mcb_synthetic.types import CameraModel, ModelGeometry, ScenePose  # noqa: E402


def geometry():
    return ModelGeometry.from_box([0.0, 0.0, 0.0], [0.070, 0.036, 0.082])


def camera():
    return CameraModel(1280, 960, 800.0, 800.0, 640.0, 480.0, 'plumb_bob', 'camera')


def allclose(actual, expected, tolerance=1e-9):
    if actual and isinstance(actual[0], (tuple, list)):
        return all(allclose(a, b, tolerance) for a, b in zip(actual, expected))
    return all(abs(float(a) - float(b)) <= tolerance for a, b in zip(actual, expected))


class TestProjection(unittest.TestCase):

    def project(self, yaw=0.0, roll=0.0, pitch=0.0, position=(0.0, 0.0, 2.0)):
        return project_model_geometry(
            geometry(), ScenePose.from_rpy(position, roll, pitch, yaw),
            ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1)), camera()
        )

    def test_camera_model_rejects_invalid_intrinsics(self):
        with self.assertRaises(ValueError):
            CameraModel(1280, 960, 0.0, 800.0, 640.0, 480.0, '', 'camera')

    def test_world_to_camera_transform(self):
        matrix = ((1, 0, 0, 1), (0, 1, 0, -2), (0, 0, 1, 3), (0, 0, 0, 1))
        transformed = transform_points([[2.0, 4.0, 5.0]], matrix)
        self.assertTrue(allclose(transformed, [[3.0, 2.0, 8.0]]))

    def test_axis_aligned_projection(self):
        result = self.project()
        self.assertTrue(result.fully_inside_image)
        self.assertGreaterEqual(result.long_side_px, result.short_side_px)
        self.assertTrue(allclose(result.center_pixel, [640.0, 480.0], tolerance=0.1))
        self.assertAlmostEqual(result.angle_rad, 0.0, places=6)

    def test_yaw_90_and_45_degrees(self):
        ninety = self.project(yaw=math.pi / 2.0)
        forty_five = self.project(yaw=math.pi / 4.0)
        self.assertAlmostEqual(abs(ninety.angle_rad), math.pi / 2.0, places=6)
        self.assertAlmostEqual(forty_five.angle_rad, math.pi / 4.0, places=6)

    def test_roll_pitch_projection_has_eight_points(self):
        result = self.project(roll=0.2, pitch=-0.15, yaw=0.3)
        self.assertEqual((len(result.corners_camera), len(result.corners_camera[0])), (8, 3))
        self.assertEqual((len(result.corners_pixel), len(result.corners_pixel[0])), (8, 2))
        self.assertGreaterEqual(len(result.convex_hull_pixel), 4)

    def test_points_behind_camera_are_rejected(self):
        with self.assertRaises(ValueError):
            self.project(position=(0.0, 0.0, -2.0))

    def test_nonfinite_transform_is_rejected(self):
        transform = ((math.nan, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))
        with self.assertRaises(ValueError):
            project_model_geometry(geometry(), ScenePose.from_rpy([0, 0, 2], 0, 0, 0), transform, camera())

    def test_outside_image_is_flagged(self):
        result = self.project(position=(4.0, 0.0, 2.0))
        self.assertFalse(result.fully_inside_image)

    def test_convex_hull_discards_interior_point(self):
        hull = convex_hull([[0, 0], [2, 0], [2, 2], [0, 2], [1, 1]])
        self.assertEqual((len(hull), len(hull[0])), (4, 2))

    def test_obb_order_is_clockwise_stable_and_not_self_intersecting(self):
        result = self.project(yaw=0.37)
        corners = result.obb_corners_pixel
        self.assertGreater(polygon_signed_area(corners), 0.0)
        start = min(range(4), key=lambda index: (corners[index][1], corners[index][0]))
        self.assertEqual(start, 0)
        edge_lengths = [math.dist(corners[index], corners[(index + 1) % 4]) for index in range(4)]
        self.assertTrue(all(value > 0.0 for value in edge_lengths))

    def test_normalized_corners_are_in_range(self):
        result = self.project(yaw=-0.7)
        values = [value for point in result.obb_corners_normalized for value in point]
        self.assertTrue(all(0.0 <= value <= 1.0 for value in values))


if __name__ == '__main__':
    unittest.main()

#!/usr/bin/env python3
"""Synthetic visible-point-cloud measurement contracts."""

import math
from pathlib import Path
import sys
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_3d_estimator import (  # noqa: E402
    EstimatorConfig,
    estimate_visible_object,
    normalize_axis_yaw,
)


def make_top_surface(length=0.070, width=0.036, height=0.082, yaw=0.0, count=21):
    points = []
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    for row in range(count):
        local_x = -length / 2.0 + length * row / (count - 1)
        for column in range(count):
            local_y = -width / 2.0 + width * column / (count - 1)
            points.append((
                -1.1 + cosine * local_x - sine * local_y,
                -0.83 + sine * local_x + cosine * local_y,
                0.741 + height,
            ))
    return points


def default_config(minimum_valid_points=100):
    return EstimatorConfig(
        working_plane_z=0.741,
        minimum_object_height=0.005,
        maximum_object_height=0.20,
        minimum_valid_points=minimum_valid_points,
        maximum_depth_std_m=0.05,
        minimum_axis_ratio=1.15,
    )


class TestEstimator(unittest.TestCase):

    def test_synthetic_box_reports_ordered_dimensions_and_center(self):
        points = make_top_surface()
        result = estimate_visible_object(
            points, points, default_config(), 0.9, 1.0, 0.001, True
        )
        self.assertTrue(result.dimension_valid)
        self.assertGreaterEqual(result.length_m, result.width_m)
        self.assertAlmostEqual(result.length_m, 0.070, delta=0.004)
        self.assertAlmostEqual(result.width_m, 0.036, delta=0.003)
        self.assertAlmostEqual(result.height_m, 0.082, delta=0.002)
        self.assertAlmostEqual(result.center_world[2], 0.782, delta=0.002)

    def test_rotated_box_yaw_is_pi_equivalent(self):
        expected = math.radians(30.0)
        points = make_top_surface(yaw=expected)
        result = estimate_visible_object(
            points, points, default_config(), 0.9, 1.0, 0.001, True
        )
        self.assertAlmostEqual(normalize_axis_yaw(result.yaw_world - expected), 0.0, delta=0.03)

    def test_surface_normal_points_up(self):
        points = make_top_surface()
        result = estimate_visible_object(
            points, points, default_config(), 0.9, 1.0, 0.001, True
        )
        self.assertTrue(result.normal_valid)
        self.assertGreater(result.surface_normal_world[2], 0.99)

    def test_insufficient_points_is_invalid(self):
        points = make_top_surface(count=5)
        result = estimate_visible_object(
            points, points, default_config(100), 0.9, 1.0, 0.001, True
        )
        self.assertFalse(result.measurement_valid)
        self.assertEqual(result.reason, 'INSUFFICIENT_DEPTH_POINTS')

    def test_detect_orientation_never_becomes_reliable_from_horizontal_box(self):
        points = make_top_surface(yaw=0.4)
        result = estimate_visible_object(
            points, points, default_config(), 0.9, 1.0, 0.001, False
        )
        self.assertFalse(result.orientation_valid)
        self.assertFalse(result.measurement_valid)
        self.assertEqual(result.reason, 'ORIENTATION_INVALID')

    def test_nearly_square_surface_has_ambiguous_orientation(self):
        points = make_top_surface(length=0.050, width=0.049)
        result = estimate_visible_object(
            points, points, default_config(), 0.9, 1.0, 0.001, True
        )
        self.assertFalse(result.orientation_valid)

    def test_asymmetric_sample_density_uses_obb_bounds_midpoint(self):
        points = []
        for local_x in [-0.035] + [-0.025] * 20 + [0.035]:
            for local_y in (-0.018, 0.0, 0.018):
                points.append((local_x, local_y, 0.823))

        result = estimate_visible_object(
            points, points, default_config(10), 0.9, 1.0, 0.001, True
        )

        self.assertAlmostEqual(result.center_world[0], 0.0, delta=0.002)

    def test_invalid_estimator_configuration_is_rejected(self):
        with self.assertRaises(ValueError):
            EstimatorConfig(0.741, 0.20, 0.005, 0)
        with self.assertRaises(ValueError):
            EstimatorConfig(float('nan'), 0.005, 0.20, 100)


if __name__ == '__main__':
    unittest.main()

#!/usr/bin/env python3
"""Truth evaluator metrics must preserve missing-observation semantics."""

import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.truth_evaluator import (  # noqa: E402
    evaluate_truth_sample,
    append_evaluation_csv,
    normal_angle_error,
    yaw_axis_error,
)


def truth():
    return {
        'sample_id': 'mcb_000019',
        'stamp': 12.5,
        'frame_id': 'world',
        'center_world_m': (1.0, 2.0, 3.0),
        'distance_camera_m': 1.25,
        'length_m': 0.070,
        'width_m': 0.036,
        'height_m': 0.082,
        'yaw_world_rad': math.pi - 0.02,
        'surface_normal_world': (0.0, 0.0, 1.0),
        'short_side_graspable': True,
        'long_side_graspable': False,
    }


def estimate():
    return {
        'detected': True,
        'orientation_valid': True,
        'measurement_valid': True,
        'grasp_feasible': True,
        'grasp_reason': 'OK',
        'center_world_m': (1.01, 2.0, 3.0),
        'distance_camera_m': 1.24,
        'length_m': 0.068,
        'width_m': 0.038,
        'height_m': 0.080,
        'yaw_world_rad': 0.01,
        'surface_normal_world': (0.0, math.sin(0.1), math.cos(0.1)),
        'recommended_grasp_type': 'top_down_short_side',
    }


class TestTruthEvaluator(unittest.TestCase):

    def test_center_distance_and_dimension_errors(self):
        row = evaluate_truth_sample(truth(), estimate())
        self.assertAlmostEqual(row['center_error_m'], 0.01)
        self.assertAlmostEqual(row['distance_error_m'], 0.01)
        self.assertAlmostEqual(row['length_error_m'], 0.002)
        self.assertAlmostEqual(row['width_error_m'], 0.002)
        self.assertAlmostEqual(row['height_error_m'], 0.002)

    def test_yaw_error_is_pi_axis_equivalent(self):
        self.assertAlmostEqual(yaw_axis_error(math.pi - 0.02, 0.01), 0.03)

    def test_surface_normal_has_separate_angular_error(self):
        self.assertAlmostEqual(
            normal_angle_error((0.0, 0.0, 1.0), (0.0, math.sin(0.1), math.cos(0.1))),
            0.1,
        )

    def test_missed_detection_does_not_fabricate_zero_errors(self):
        missing = estimate()
        missing.update({'detected': False, 'measurement_valid': False})
        for key in tuple(missing):
            if key.endswith('_m') or key.endswith('_rad') or key.endswith('_world'):
                missing.pop(key, None)
        row = evaluate_truth_sample(truth(), missing)
        for key in (
            'center_error_m', 'distance_error_m', 'length_error_m',
            'width_error_m', 'height_error_m', 'yaw_error_rad',
            'normal_error_rad',
        ):
            self.assertIsNone(row[key], key)

    def test_invalid_measurement_does_not_compute_errors_from_stale_values(self):
        invalid = estimate()
        invalid['measurement_valid'] = False
        row = evaluate_truth_sample(truth(), invalid)
        self.assertIsNone(row['center_error_m'])
        self.assertIsNone(row['yaw_error_rad'])

    def test_csv_serializes_missing_errors_as_empty_fields(self):
        missing = estimate()
        missing.update({'detected': False, 'measurement_valid': False})
        row = evaluate_truth_sample(truth(), missing)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'evaluation' / 'v2_vs_truth.csv'
            append_evaluation_csv(path, row)
            lines = path.read_text(encoding='utf-8').splitlines()
        self.assertEqual(len(lines), 2)
        header = lines[0].split(',')
        values = lines[1].split(',')
        self.assertEqual(values[header.index('center_error_m')], '')
        self.assertEqual(values[header.index('yaw_error_rad')], '')

    def test_ros_node_does_not_shadow_rclpy_subscription_storage(self):
        source = (
            Path(__file__).resolve().parents[1]
            / 'vision' / 'mcb_synthetic' / 'truth_evaluator_node.py'
        ).read_text(encoding='utf-8')
        self.assertNotIn('def _subscriptions(', source)
        self.assertIn('def _create_subscriptions(', source)


if __name__ == '__main__':
    unittest.main()

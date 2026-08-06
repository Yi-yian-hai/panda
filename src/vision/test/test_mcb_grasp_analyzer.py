#!/usr/bin/env python3
"""Gripper opening and measurement-quality feasibility contracts."""

from pathlib import Path
import sys
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_grasp_analyzer import (  # noqa: E402
    GripperConfig,
    analyze_grasp_feasibility,
)


def gripper(max_opening=0.085, margin=0.005):
    return GripperConfig(
        max_opening_m=max_opening,
        min_opening_m=0.0,
        opening_safety_margin_m=margin,
        finger_pad_length_m=0.030,
        minimum_contact_height_m=0.015,
        minimum_effective_width_m=0.005,
    )


def analyze(length=0.070, width=0.036, height=0.082, **overrides):
    inputs = dict(
        measurement_valid=True,
        dimension_valid=True,
        orientation_valid=True,
        normal_valid=True,
        tf_valid=True,
        depth_valid=True,
        inside_pickup_roi=True,
        approach_clear=True,
        occlusion_score=1.0,
        point_count=400,
        minimum_valid_points=100,
        detection_confidence=0.9,
        minimum_detection_confidence=0.5,
        measurement_score=0.9,
        minimum_measurement_score=0.6,
        length_m=length,
        width_m=width,
        height_m=height,
    )
    inputs.update(overrides)
    return analyze_grasp_feasibility(gripper(), **inputs)


class TestGraspAnalyzer(unittest.TestCase):

    def test_invalid_gripper_opening_configuration_is_rejected(self):
        with self.assertRaises(ValueError):
            gripper(max_opening=-0.01)
        with self.assertRaises(ValueError):
            gripper(max_opening=float('nan'))

    def test_36_mm_short_side_is_graspable_with_margin(self):
        result = analyze(width=0.036)
        self.assertTrue(result.short_side.feasible)
        self.assertAlmostEqual(result.short_side.required_width_m, 0.046)

    def test_object_over_maximum_opening_is_rejected(self):
        result = analyze(width=0.080)
        self.assertFalse(result.short_side.feasible)
        self.assertEqual(result.short_side.reason, 'OBJECT_TOO_WIDE')

    def test_safety_margin_can_make_object_ungraspable(self):
        result = analyze_grasp_feasibility(
            gripper(max_opening=0.085, margin=0.005),
            measurement_valid=True, dimension_valid=True, orientation_valid=True,
            normal_valid=True, tf_valid=True, depth_valid=True,
            inside_pickup_roi=True, approach_clear=True, occlusion_score=1.0,
            point_count=400, minimum_valid_points=100,
            detection_confidence=0.9, minimum_detection_confidence=0.5,
            measurement_score=0.9, minimum_measurement_score=0.6,
            length_m=0.09, width_m=0.076, height_m=0.082,
        )
        self.assertFalse(result.short_side.feasible)
        self.assertEqual(result.short_side.reason, 'OBJECT_TOO_WIDE')

    def test_long_side_is_checked_independently(self):
        result = analyze(length=0.070)
        self.assertTrue(result.long_side.feasible)
        self.assertAlmostEqual(result.long_side.required_width_m, 0.080)

    def test_low_contact_height_is_rejected(self):
        result = analyze(height=0.010)
        self.assertEqual(result.reason, 'INSUFFICIENT_CONTACT_HEIGHT')

    def test_low_measurement_quality_is_not_recommended(self):
        result = analyze(measurement_score=0.4)
        self.assertFalse(result.feasible)
        self.assertEqual(result.reason, 'LOW_MEASUREMENT_QUALITY')

    def test_tf_failure_is_safe(self):
        result = analyze(tf_valid=False)
        self.assertFalse(result.feasible)
        self.assertEqual(result.reason, 'TF_UNAVAILABLE')

    def test_outside_roi_and_blocked_approach_have_explicit_reasons(self):
        self.assertEqual(analyze(inside_pickup_roi=False).reason, 'OUTSIDE_PICKUP_ROI')
        self.assertEqual(analyze(approach_clear=False).reason, 'APPROACH_BLOCKED')


if __name__ == '__main__':
    unittest.main()

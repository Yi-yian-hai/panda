#!/usr/bin/env python3
"""Red tests for MCB depth visibility and extreme-occlusion policy."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.visibility import (
    VisibilityResult,
    measure_depth_visibility,
    validate_extreme_occlusion,
)


POLYGON = (
    (1.0, 1.0),
    (8.0, 1.0),
    (8.0, 8.0),
    (1.0, 8.0),
)


class TestDepthVisibility(unittest.TestCase):

    def test_unchanged_depth_is_fully_visible(self):
        baseline = np.ones((10, 10), dtype=np.float32)

        result = measure_depth_visibility(
            baseline,
            baseline.copy(),
            POLYGON,
            depth_tolerance_m=0.008,
            minimum_valid_fraction=0.60,
            erosion_pixels=0,
        )

        self.assertTrue(result.accepted_depth_support)
        self.assertAlmostEqual(
            result.valid_depth_fraction,
            1.0,
        )
        self.assertAlmostEqual(
            result.measured_visible_fraction,
            1.0,
        )

    def test_front_occluder_reduces_visibility_below_fifteen_percent(self):
        baseline = np.ones((10, 10), dtype=np.float32)
        occluded = baseline.copy()

        occluded[1:9, 1:9] = 0.5
        occluded[1:2, 1:9] = 1.0

        result = measure_depth_visibility(
            baseline,
            occluded,
            POLYGON,
            depth_tolerance_m=0.008,
            minimum_valid_fraction=0.60,
            erosion_pixels=0,
        )

        self.assertTrue(result.accepted_depth_support)
        self.assertLess(
            result.measured_visible_fraction,
            0.15,
        )

    def test_depth_difference_inside_tolerance_counts_as_visible(self):
        baseline = np.ones((10, 10), dtype=np.float32)
        occluded = baseline + np.float32(0.007)

        result = measure_depth_visibility(
            baseline,
            occluded,
            POLYGON,
            depth_tolerance_m=0.008,
            minimum_valid_fraction=0.60,
            erosion_pixels=0,
        )

        self.assertAlmostEqual(
            result.measured_visible_fraction,
            1.0,
        )

    def test_depth_difference_outside_tolerance_counts_as_hidden(self):
        baseline = np.ones((10, 10), dtype=np.float32)
        occluded = baseline + np.float32(0.009)

        result = measure_depth_visibility(
            baseline,
            occluded,
            POLYGON,
            depth_tolerance_m=0.008,
            minimum_valid_fraction=0.60,
            erosion_pixels=0,
        )

        self.assertAlmostEqual(
            result.measured_visible_fraction,
            0.0,
        )

    def test_insufficient_valid_baseline_depth_is_rejected(self):
        baseline = np.full(
            (10, 10),
            np.nan,
            dtype=np.float32,
        )
        baseline[1:3, 1:3] = 1.0
        occluded = baseline.copy()

        result = measure_depth_visibility(
            baseline,
            occluded,
            POLYGON,
            depth_tolerance_m=0.008,
            minimum_valid_fraction=0.60,
            erosion_pixels=0,
        )

        self.assertFalse(result.accepted_depth_support)
        self.assertLess(
            result.valid_depth_fraction,
            0.60,
        )

    def test_mismatched_depth_shapes_are_rejected(self):
        with self.assertRaisesRegex(
            ValueError,
            "shape",
        ):
            measure_depth_visibility(
                np.ones((10, 10), dtype=np.float32),
                np.ones((9, 10), dtype=np.float32),
                POLYGON,
            )


class TestExtremeOcclusionPolicy(unittest.TestCase):

    def visibility(
        self,
        valid_fraction=0.70,
        visible_fraction=0.10,
        accepted=True,
    ):
        return VisibilityResult(
            valid_depth_fraction=valid_fraction,
            measured_visible_fraction=visible_fraction,
            baseline_valid_pixels=700,
            visible_pixels=70,
            accepted_depth_support=accepted,
        )

    def test_all_thresholds_pass(self):
        self.assertIsNone(
            validate_extreme_occlusion(
                occluder_count=2,
                geometric_coverage_fraction=0.91,
                visibility=self.visibility(),
                minimum_occluders=2,
                minimum_geometric_coverage=0.90,
                maximum_visible_fraction=0.15,
            )
        )

    def test_one_occluder_is_rejected(self):
        with self.assertRaisesRegex(
            ValueError,
            "OCCLUDER_COUNT_TOO_SMALL",
        ):
            validate_extreme_occlusion(
                1,
                0.95,
                self.visibility(),
                2,
                0.90,
                0.15,
            )

    def test_geometric_coverage_below_ninety_percent_is_rejected(self):
        with self.assertRaisesRegex(
            ValueError,
            "GEOMETRIC_COVERAGE_TOO_SMALL",
        ):
            validate_extreme_occlusion(
                2,
                0.89,
                self.visibility(),
                2,
                0.90,
                0.15,
            )

    def test_insufficient_depth_support_is_rejected(self):
        with self.assertRaisesRegex(
            ValueError,
            "BASELINE_DEPTH_SUPPORT_TOO_SMALL",
        ):
            validate_extreme_occlusion(
                2,
                0.95,
                self.visibility(
                    valid_fraction=0.50,
                    accepted=False,
                ),
                2,
                0.90,
                0.15,
            )

    def test_visible_fraction_equal_to_threshold_is_rejected(self):
        with self.assertRaisesRegex(
            ValueError,
            "MEASURED_VISIBILITY_TOO_HIGH",
        ):
            validate_extreme_occlusion(
                2,
                0.95,
                self.visibility(visible_fraction=0.15),
                2,
                0.90,
                0.15,
            )


if __name__ == "__main__":
    unittest.main()

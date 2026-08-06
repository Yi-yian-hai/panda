#!/usr/bin/env python3
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1]),
)

from vision.mcb_synthetic.randomization import (
    sample_extreme_occluders,
)


TARGET_SIZE = (0.10, 0.06, 0.03)


class TestExtremeOccluderProjectionSafety(
    unittest.TestCase
):

    def sample(self, seed):
        return sample_extreme_occluders(
            seed,
            TARGET_SIZE,
            minimum_count=2,
            maximum_count=3,
            minimum_coverage=0.90,
            maximum_coverage=0.98,
        )

    def test_physical_span_covers_rotated_xy_diagonal(
        self,
    ):
        target_diagonal = math.hypot(
            TARGET_SIZE[0],
            TARGET_SIZE[1],
        )

        for seed in range(20):
            plan = self.sample(seed)

            left_edge = min(
                item.offset_xy_m[0]
                - item.size_m[0] / 2.0
                for item in plan.occluders
            )

            right_edge = max(
                item.offset_xy_m[0]
                + item.size_m[0] / 2.0
                for item in plan.occluders
            )

            physical_span = (
                right_edge - left_edge
            )

            required_span = (
                target_diagonal
                * plan.geometric_coverage_fraction
            )

            self.assertGreaterEqual(
                physical_span,
                required_span,
                msg=(
                    "seed={} physical_span={} "
                    "required_span={}"
                ).format(
                    seed,
                    physical_span,
                    required_span,
                ),
            )

    def test_adjacent_plates_have_overlap_margin(
        self,
    ):
        for seed in range(20):
            plan = self.sample(seed)

            ordered = sorted(
                plan.occluders,
                key=lambda item:
                    item.offset_xy_m[0],
            )

            for previous, following in zip(
                ordered,
                ordered[1:],
            ):
                previous_right = (
                    previous.offset_xy_m[0]
                    + previous.size_m[0] / 2.0
                )

                following_left = (
                    following.offset_xy_m[0]
                    - following.size_m[0] / 2.0
                )

                overlap = (
                    previous_right
                    - following_left
                )

                self.assertGreaterEqual(
                    overlap,
                    0.001,
                    msg=(
                        "seed={} overlap={}"
                    ).format(
                        seed,
                        overlap,
                    ),
                )


if __name__ == "__main__":
    unittest.main()

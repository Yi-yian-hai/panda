#!/usr/bin/env python3
"""Red tests for deterministic upright, sideways, and inverted MCB poses."""

from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.sampling import (
    PoseModeConfig,
    PoseSamplingConfig,
    sample_pose_mode,
)


def distance_to_abs_degrees(value_rad, target_deg):
    return abs(abs(math.degrees(value_rad)) - float(target_deg))


class TestPoseModes(unittest.TestCase):

    def setUp(self):
        self.base = PoseSamplingConfig(
            pickup_center_x=-1.11053,
            pickup_center_y=-0.83199,
            position_x_half_range_m=0.08,
            position_y_half_range_m=0.12,
            yaw_min_rad=-math.pi,
            yaw_max_rad=math.pi,
            roll_min_rad=math.radians(-12.0),
            roll_max_rad=math.radians(12.0),
            pitch_min_rad=math.radians(-12.0),
            pitch_max_rad=math.radians(12.0),
        )
        self.modes = PoseModeConfig(
            upright_tilt_deg=12.0,
            sideways_jitter_deg=6.0,
            inverted_jitter_deg=6.0,
        )

    def assert_common_ranges(self, pose):
        self.assertGreaterEqual(pose.position_world[0], -1.19053)
        self.assertLessEqual(pose.position_world[0], -1.03053)
        self.assertGreaterEqual(pose.position_world[1], -0.95199)
        self.assertLessEqual(pose.position_world[1], -0.71199)
        self.assertGreaterEqual(pose.yaw_rad, -math.pi)
        self.assertLessEqual(pose.yaw_rad, math.pi)

    def test_upright_roll_and_pitch_stay_within_twelve_degrees(self):
        for seed in range(100):
            pose = sample_pose_mode(
                self.base,
                self.modes,
                "upright",
                seed,
            )
            self.assert_common_ranges(pose)
            self.assertLessEqual(
                abs(math.degrees(pose.roll_rad)),
                12.0,
            )
            self.assertLessEqual(
                abs(math.degrees(pose.pitch_rad)),
                12.0,
            )

    def test_sideways_places_one_axis_near_ninety_degrees(self):
        for seed in range(100):
            pose = sample_pose_mode(
                self.base,
                self.modes,
                "sideways",
                seed,
            )
            self.assert_common_ranges(pose)
            nearest = min(
                distance_to_abs_degrees(pose.roll_rad, 90.0),
                distance_to_abs_degrees(pose.pitch_rad, 90.0),
            )
            self.assertLessEqual(nearest, 6.0)

    def test_inverted_places_one_axis_near_one_eighty_degrees(self):
        for seed in range(100):
            pose = sample_pose_mode(
                self.base,
                self.modes,
                "inverted",
                seed,
            )
            self.assert_common_ranges(pose)
            nearest = min(
                distance_to_abs_degrees(pose.roll_rad, 180.0),
                distance_to_abs_degrees(pose.pitch_rad, 180.0),
            )
            self.assertLessEqual(nearest, 6.0)

    def test_same_seed_and_mode_are_deterministic(self):
        for mode in ("upright", "sideways", "inverted"):
            with self.subTest(mode=mode):
                self.assertEqual(
                    sample_pose_mode(self.base, self.modes, mode, 37),
                    sample_pose_mode(self.base, self.modes, mode, 37),
                )

    def test_unknown_pose_mode_is_rejected(self):
        with self.assertRaisesRegex(
            ValueError,
            "unsupported pose_mode",
        ):
            sample_pose_mode(
                self.base,
                self.modes,
                "diagonal",
                7,
            )


if __name__ == "__main__":
    unittest.main()

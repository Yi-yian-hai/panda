#!/usr/bin/env python3
"""Phase 1 tests for deterministic dataset sampling."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.sampling import (  # noqa: E402
    PoseSamplingConfig,
    assign_split,
    sample_scene_pose,
)


class TestSampling(unittest.TestCase):

    def test_fixed_seed_repeats_pose_exactly(self):
        config = PoseSamplingConfig()
        first = sample_scene_pose(config, seed=20260805)
        second = sample_scene_pose(config, seed=20260805)
        self.assertEqual(first, second)
        self.assertNotEqual(first, sample_scene_pose(config, seed=20260806))

    def test_sample_is_within_configured_ranges(self):
        config = PoseSamplingConfig()
        pose = sample_scene_pose(config, seed=4)
        self.assertLessEqual(abs(pose.position_world[0] - config.pickup_center_x), config.position_x_half_range_m)
        self.assertLessEqual(abs(pose.position_world[1] - config.pickup_center_y), config.position_y_half_range_m)
        self.assertGreaterEqual(pose.roll_rad, config.roll_min_rad)
        self.assertLessEqual(pose.roll_rad, config.roll_max_rad)

    def test_scene_group_split_is_stable(self):
        values = [assign_split('scene-{0}'.format(i), 77) for i in range(100)]
        self.assertEqual(values, [assign_split('scene-{0}'.format(i), 77) for i in range(100)])
        self.assertTrue(set(values).issubset({'train', 'val', 'test'}))
        self.assertGreater(values.count('train'), values.count('val'))
        self.assertGreater(values.count('val'), 0)
        self.assertGreater(values.count('test'), 0)

    def test_invalid_split_ratios_are_rejected(self):
        with self.assertRaises(ValueError):
            assign_split('scene', 1, train_ratio=0.7, val_ratio=0.4, test_ratio=-0.1)


if __name__ == '__main__':
    unittest.main()

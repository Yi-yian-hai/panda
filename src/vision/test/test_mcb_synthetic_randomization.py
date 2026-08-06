#!/usr/bin/env python3
"""Phase 3 deterministic randomization and generation safety contracts."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.randomization import (  # noqa: E402
    estimate_dataset_storage,
    occluder_box_sdf,
    sample_scene_randomization,
    validate_requested_sample_count,
)


class TestRandomization(unittest.TestCase):

    def test_same_seed_repeats_lighting_and_occluders(self):
        first = sample_scene_randomization(20260805, True, True, 2)
        second = sample_scene_randomization(20260805, True, True, 2)
        self.assertEqual(first, second)
        self.assertNotEqual(first, sample_scene_randomization(20260806, True, True, 2))

    def test_occluders_use_only_dataset_prefix_and_bounded_geometry(self):
        for seed in range(30):
            result = sample_scene_randomization(seed, False, True, 2)
            self.assertLessEqual(len(result.occluders), 2)
            for occluder in result.occluders:
                self.assertTrue(occluder.name.startswith('dg_mcb_dataset_occluder_'))
                self.assertTrue(all(0.005 <= value <= 0.10 for value in occluder.size_m))
                self.assertLessEqual(abs(occluder.offset_xy_m[0]), 0.06)
                self.assertLessEqual(abs(occluder.offset_xy_m[1]), 0.06)

    def test_disabled_randomization_records_explicit_reasons(self):
        result = sample_scene_randomization(1, False, False, 2)
        self.assertEqual(result.lighting['disabled_reason'], 'CONFIG_DISABLED')
        self.assertEqual(result.occlusion_mode, 'disabled')
        self.assertEqual(result.occluders, ())

    def test_generated_occluder_sdf_is_static_and_uses_requested_size(self):
        sdf = occluder_box_sdf((0.01, 0.02, 0.03), (0.2, 0.3, 0.4, 1.0))
        self.assertIn('<static>true</static>', sdf)
        self.assertIn('<size>0.010000 0.020000 0.030000</size>', sdf)
        self.assertNotIn('outfeed_photoeye', sdf)

    def test_more_than_200_samples_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_requested_sample_count(201)
        self.assertEqual(validate_requested_sample_count(200), 200)

    def test_storage_estimate_scales_with_sample_count(self):
        estimate = estimate_dataset_storage(20, 1280, 960, 4)
        self.assertEqual(estimate['depth_bytes_per_sample'], 1280 * 960 * 4)
        self.assertGreater(estimate['total_bytes'], estimate['depth_bytes_per_sample'] * 20)


if __name__ == '__main__':
    unittest.main()

#!/usr/bin/env python3
"""Phase 2 safety tests for dataset-only Gazebo entity cleanup."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.gazebo_client import (  # noqa: E402
    DATASET_TARGET_ENTITY,
    cleanup_candidates,
    require_dataset_entity_name,
)


class TestGazeboSafety(unittest.TestCase):

    def test_cleanup_only_selects_dataset_target_and_occluder_prefix(self):
        names = (
            DATASET_TARGET_ENTITY,
            'dg_mcb_dataset_occluder_0',
            'outfeed_photoeye',
            'dg_mcb_outfeed_test',
            'robot3_cell',
        )
        self.assertEqual(
            cleanup_candidates(names),
            (DATASET_TARGET_ENTITY, 'dg_mcb_dataset_occluder_0'),
        )

    def test_production_entities_are_explicitly_rejected(self):
        for name in ('outfeed_photoeye', 'dg_mcb_outfeed_test', 'robot3_cell'):
            with self.subTest(name=name), self.assertRaises(ValueError):
                require_dataset_entity_name(name)


if __name__ == '__main__':
    unittest.main()

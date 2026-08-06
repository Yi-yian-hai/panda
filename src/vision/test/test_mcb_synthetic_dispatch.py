#!/usr/bin/env python3
from collections import Counter
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.generator_node import (
    GenerationError,
    attempt_seed,
    build_v3_identity,
    sample_handler_name,
)
from vision.mcb_synthetic.planning import (
    SamplePlan,
    build_trial_plans,
)


class TestV3Dispatch(unittest.TestCase):

    def setUp(self):
        self.plans = build_trial_plans(20260805)

    def test_attempt_seed(self):
        plan = self.plans[37]
        self.assertEqual(attempt_seed(plan, 0), plan.scene_seed)
        self.assertEqual(
            attempt_seed(plan, 1),
            plan.scene_seed + 1000003,
        )
        with self.assertRaisesRegex(ValueError, "attempt"):
            attempt_seed(plan, -1)

    def test_handler_mapping_exact_quota(self):
        counts = Counter(
            sample_handler_name(plan)
            for plan in self.plans
        )
        self.assertEqual(
            counts,
            Counter(
                {
                    "positive": 600,
                    "empty_scene": 80,
                    "industrial_clutter": 60,
                    "similar_object": 40,
                    "extreme_occlusion": 20,
                }
            ),
        )

    def test_identity_contains_v3_fields(self):
        plan = self.plans[0]
        identity = build_v3_identity(plan, 2)
        self.assertEqual(identity["sample_id"], plan.sample_id)
        self.assertEqual(identity["split"], plan.split)
        self.assertEqual(
            identity["sample_kind"],
            plan.sample_kind,
        )
        self.assertEqual(identity["pose_mode"], plan.pose_mode)
        self.assertEqual(
            identity["negative_kind"],
            plan.negative_kind,
        )
        self.assertEqual(identity["plan_seed"], plan.plan_seed)
        self.assertEqual(
            identity["attempt_seed"],
            plan.scene_seed + 2 * 1000003,
        )
        self.assertEqual(
            identity["scene_group_id"],
            "scene-{0:06d}".format(plan.sample_index),
        )

    def test_invalid_plan_is_rejected(self):
        invalid = SamplePlan(
            sample_index=0,
            sample_id="mcb_000000",
            split="train",
            sample_kind="positive",
            pose_mode=None,
            negative_kind="empty_scene",
            similar_object_source=None,
            model_slot=None,
            plan_seed=1,
            scene_seed=2,
            augmentation_seed=3,
        )
        with self.assertRaisesRegex(
            GenerationError,
            "INVALID_SAMPLE_PLAN",
        ):
            sample_handler_name(invalid)


class TestExtremeOccluderPlanning(unittest.TestCase):

    def helper(self):
        from vision.mcb_synthetic import randomization

        self.assertTrue(
            hasattr(
                randomization,
                "sample_extreme_occluders",
            ),
            "sample_extreme_occluders must exist",
        )
        return randomization.sample_extreme_occluders

    def test_same_seed_is_deterministic_and_within_bounds(self):
        from vision.mcb_synthetic.gazebo_client import (
            DATASET_OCCLUDER_PREFIX,
        )

        sample = self.helper()
        first = sample(
            20260806,
            (0.10, 0.06, 0.03),
        )
        second = sample(
            20260806,
            (0.10, 0.06, 0.03),
        )

        self.assertEqual(first, second)
        self.assertIn(len(first.occluders), (2, 3))
        self.assertGreaterEqual(
            first.geometric_coverage_fraction,
            0.90,
        )
        self.assertLessEqual(
            first.geometric_coverage_fraction,
            0.98,
        )
        self.assertEqual(
            [item.name for item in first.occluders],
            [
                DATASET_OCCLUDER_PREFIX + str(index)
                for index in range(len(first.occluders))
            ],
        )

    def test_invalid_count_or_coverage_bounds_are_rejected(self):
        sample = self.helper()

        with self.assertRaises(ValueError):
            sample(
                1,
                (0.10, 0.06, 0.03),
                minimum_count=1,
            )
        with self.assertRaises(ValueError):
            sample(
                1,
                (0.10, 0.06, 0.03),
                minimum_coverage=0.99,
                maximum_coverage=0.98,
            )




if __name__ == "__main__":
    unittest.main()

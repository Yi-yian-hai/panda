#!/usr/bin/env python3
"""Red tests for exact deterministic MCB V3 sample planning."""

from collections import Counter
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.planning import build_trial_plans, plan_for_index


class TestTrialPlanning(unittest.TestCase):

    def test_exact_trial_quotas(self):
        plans = build_trial_plans(20260805)

        self.assertEqual(len(plans), 800)
        self.assertEqual(
            Counter(plan.split for plan in plans),
            {"train": 640, "val": 80, "test": 80},
        )
        self.assertEqual(
            Counter(plan.sample_kind for plan in plans),
            {"positive": 600, "hard_negative": 200},
        )
        self.assertEqual(
            Counter(
                plan.pose_mode
                for plan in plans
                if plan.sample_kind == "positive"
            ),
            {"upright": 420, "sideways": 150, "inverted": 30},
        )
        self.assertEqual(
            Counter(
                plan.negative_kind
                for plan in plans
                if plan.sample_kind == "hard_negative"
            ),
            {
                "empty_scene": 80,
                "industrial_clutter": 60,
                "similar_object": 40,
                "extreme_occlusion": 20,
            },
        )
        self.assertEqual(
            Counter(
                plan.similar_object_source
                for plan in plans
                if plan.negative_kind == "similar_object"
            ),
            {"geometry": 20, "industrial_model": 20},
        )

    def test_each_split_has_exact_subquotas(self):
        plans = build_trial_plans(20260805)
        expected = {
            "train": {
                ("positive", "upright"): 336,
                ("positive", "sideways"): 120,
                ("positive", "inverted"): 24,
                ("hard_negative", "empty_scene"): 64,
                ("hard_negative", "industrial_clutter"): 48,
                ("hard_negative", "similar_object"): 32,
                ("hard_negative", "extreme_occlusion"): 16,
            },
            "val": {
                ("positive", "upright"): 42,
                ("positive", "sideways"): 15,
                ("positive", "inverted"): 3,
                ("hard_negative", "empty_scene"): 8,
                ("hard_negative", "industrial_clutter"): 6,
                ("hard_negative", "similar_object"): 4,
                ("hard_negative", "extreme_occlusion"): 2,
            },
            "test": {
                ("positive", "upright"): 42,
                ("positive", "sideways"): 15,
                ("positive", "inverted"): 3,
                ("hard_negative", "empty_scene"): 8,
                ("hard_negative", "industrial_clutter"): 6,
                ("hard_negative", "similar_object"): 4,
                ("hard_negative", "extreme_occlusion"): 2,
            },
        }

        for split, expected_counts in expected.items():
            actual = Counter()
            for plan in plans:
                if plan.split != split:
                    continue
                subtype = (
                    plan.pose_mode
                    if plan.sample_kind == "positive"
                    else plan.negative_kind
                )
                actual[(plan.sample_kind, subtype)] += 1
            self.assertEqual(actual, expected_counts)

    def test_same_seed_is_identical(self):
        self.assertEqual(
            build_trial_plans(20260805),
            build_trial_plans(20260805),
        )

    def test_different_seed_changes_order_not_quota(self):
        first = build_trial_plans(20260805)
        second = build_trial_plans(20260806)

        self.assertNotEqual(first, second)

        key = lambda plan: (
            plan.split,
            plan.sample_kind,
            plan.pose_mode,
            plan.negative_kind,
            plan.similar_object_source,
        )
        self.assertEqual(
            Counter(key(plan) for plan in first),
            Counter(key(plan) for plan in second),
        )

    def test_plan_lookup_is_index_stable(self):
        plans = build_trial_plans(20260805)

        self.assertEqual(plan_for_index(plans, 37), plans[37])

        with self.assertRaises(IndexError):
            plan_for_index(plans, -1)

        with self.assertRaises(IndexError):
            plan_for_index(plans, 800)

    def test_ids_and_indices_are_unique_and_contiguous(self):
        plans = build_trial_plans(20260805)

        self.assertEqual(
            [plan.sample_index for plan in plans],
            list(range(800)),
        )
        self.assertEqual(
            [plan.sample_id for plan in plans],
            [f"mcb_{index:06d}" for index in range(800)],
        )


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Tests for deterministic Matrix80 selection and profile validation."""

from collections import Counter
from copy import deepcopy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.matrix80_profile import (
    MATRIX80_SPLIT_QUOTAS,
    matrix80_bucket_key,
    matrix80_profile_dict,
    select_matrix80_plans,
    validate_matrix80_profile,
)
from vision.mcb_synthetic.planning import build_trial_plans


def flattened_quotas():
    return {
        (split, subtype): count
        for split, quotas in MATRIX80_SPLIT_QUOTAS.items()
        for subtype, count in quotas.items()
    }


class TestMatrix80Selection(unittest.TestCase):

    def setUp(self):
        self.plans = build_trial_plans(20260805)

    def test_exact_matrix80_quotas_and_uniqueness(self):
        selected = select_matrix80_plans(self.plans)

        self.assertEqual(len(selected), 80)
        self.assertEqual(
            Counter(plan.split for plan in selected),
            {"train": 64, "val": 8, "test": 8},
        )
        self.assertEqual(
            Counter(
                plan.pose_mode
                for plan in selected
                if plan.sample_kind == "positive"
            ),
            {"upright": 42, "sideways": 15, "inverted": 3},
        )
        self.assertEqual(
            Counter(
                plan.negative_kind
                for plan in selected
                if plan.sample_kind == "hard_negative"
            ),
            {
                "empty_scene": 8,
                "industrial_clutter": 6,
                "similar_object": 4,
                "extreme_occlusion": 2,
            },
        )
        self.assertEqual(
            Counter(
                plan.similar_object_source
                for plan in selected
                if plan.negative_kind == "similar_object"
            ),
            {"geometry": 2, "industrial_model": 2},
        )
        self.assertEqual(
            Counter(matrix80_bucket_key(plan) for plan in selected),
            Counter(flattened_quotas()),
        )
        self.assertEqual(
            [plan.sample_index for plan in selected],
            sorted(plan.sample_index for plan in selected),
        )
        self.assertEqual(
            len({plan.sample_index for plan in selected}),
            80,
        )
        self.assertEqual(
            len({plan.sample_id for plan in selected}),
            80,
        )

    def test_selection_is_deterministic(self):
        self.assertEqual(
            select_matrix80_plans(build_trial_plans(20260805)),
            select_matrix80_plans(build_trial_plans(20260805)),
        )

    def test_undersupplied_bucket_is_rejected(self):
        with self.assertRaisesRegex(
            ValueError,
            "MATRIX80_BUCKET_UNDERSUPPLIED",
        ):
            select_matrix80_plans(self.plans[:20])

    def test_profile_round_trip_is_valid(self):
        profile = matrix80_profile_dict(self.plans)

        self.assertEqual(profile["profile_name"], "mcb_v3_matrix80")
        self.assertEqual(profile["plan_profile"], "trial_800")
        self.assertEqual(profile["random_seed"], 20260805)
        self.assertEqual(profile["batch_size"], 10)
        self.assertEqual(profile["batch_count"], 8)
        self.assertEqual(profile["expected"]["total"], 80)
        self.assertEqual(len(profile["samples"]), 80)
        self.assertIsNone(
            validate_matrix80_profile(profile, self.plans)
        )

    def test_tampered_profile_is_rejected(self):
        profile = matrix80_profile_dict(self.plans)
        tampered_profile = deepcopy(profile)
        tampered_profile["samples"][0]["split"] = "tampered"

        with self.assertRaisesRegex(
            ValueError,
            "MATRIX80_PROFILE_MISMATCH",
        ):
            validate_matrix80_profile(
                tampered_profile,
                self.plans,
            )


class TestMatrix80MaterializedConfig(unittest.TestCase):

    def test_materialized_yaml_matches_deterministic_profile(self):
        import yaml

        package = Path(__file__).resolve().parents[1]
        profile_path = package / "config" / "mcb_synthetic_matrix80.yaml"
        profile = yaml.safe_load(
            profile_path.read_text(encoding="utf-8")
        )

        plans = build_trial_plans(20260805)
        validate_matrix80_profile(profile, plans)

        self.assertEqual(profile["profile_name"], "mcb_v3_matrix80")
        self.assertEqual(profile["plan_profile"], "trial_800")
        self.assertEqual(profile["random_seed"], 20260805)
        self.assertEqual(profile["batch_size"], 10)
        self.assertEqual(profile["batch_count"], 8)
        self.assertEqual(profile["expected"]["total"], 80)
        self.assertEqual(len(profile["samples"]), 80)

        required_fields = {
            "sample_index",
            "sample_id",
            "split",
            "sample_kind",
            "pose_mode",
            "negative_kind",
            "similar_object_source",
        }

        for sample in profile["samples"]:
            self.assertTrue(required_fields.issubset(sample))

        self.assertEqual(
            [item["sample_index"] for item in profile["samples"]],
            sorted(item["sample_index"] for item in profile["samples"]),
        )
        self.assertEqual(
            len({item["sample_id"] for item in profile["samples"]}),
            80,
        )

if __name__ == "__main__":
    unittest.main()

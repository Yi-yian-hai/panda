#!/usr/bin/env python3
"""MCB V3 semantic audit and exact 800-record quota tests."""

import importlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.planning import build_trial_plans


LABEL = "0 0.30 0.30 0.60 0.30 0.60 0.60 0.30 0.60"


def audit_module():
    try:
        return importlib.import_module("vision.mcb_synthetic.audit")
    except ModuleNotFoundError as exc:
        raise AssertionError(
            "vision.mcb_synthetic.audit must exist"
        ) from exc


def create_record(root, plan, label_override=None, metadata_updates=None):
    files = {
        "image": "images/{0}/{1}.png".format(plan.split, plan.sample_id),
        "label": "labels/{0}/{1}.txt".format(plan.split, plan.sample_id),
        "depth": "depth/{0}/{1}.npy".format(plan.split, plan.sample_id),
        "metadata": "metadata/{0}/{1}.json".format(
            plan.split, plan.sample_id
        ),
        "preview": "previews/{0}.png".format(plan.sample_id),
    }
    for relative in files.values():
        path = root / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"x")

    label_path = root / files["label"]
    if label_override is None:
        label_text = LABEL + "\n" if plan.sample_kind == "positive" else ""
    else:
        label_text = label_override
    label_path.write_text(label_text, encoding="utf-8")

    metadata = {
        "schema_version": 2,
        "sample_id": plan.sample_id,
        "split": plan.split,
        "seed": int(plan.scene_seed),
        "scene_group_id": "scene-{0:06d}".format(plan.sample_index),
        "sample_kind": plan.sample_kind,
        "pose_mode": plan.pose_mode,
        "negative_kind": plan.negative_kind,
        "similar_object_source": plan.similar_object_source,
    }
    if metadata_updates:
        metadata.update(metadata_updates)

    (root / files["metadata"]).write_text(
        json.dumps(metadata), encoding="utf-8"
    )

    return {
        "sample_id": plan.sample_id,
        "split": plan.split,
        "seed": int(plan.scene_seed),
        "scene_group_id": "scene-{0:06d}".format(plan.sample_index),
        "sample_kind": plan.sample_kind,
        "pose_mode": plan.pose_mode,
        "negative_kind": plan.negative_kind,
        "files": files,
    }


def write_manifest(root, records):
    path = root / "manifests" / "samples.jsonl"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        "".join(json.dumps(record) + "\n" for record in records),
        encoding="utf-8",
    )


class TestV3AuditSemantics(unittest.TestCase):

    def plan(self, predicate):
        return next(
            plan
            for plan in build_trial_plans(20260805)
            if predicate(plan)
        )

    def test_hard_negative_with_nonempty_label_is_rejected(self):
        module = audit_module()
        plan = self.plan(
            lambda item: item.sample_kind == "hard_negative"
            and item.negative_kind == "empty_scene"
        )
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            record = create_record(
                root, plan, label_override=LABEL + "\n"
            )
            write_manifest(root, [record])
            summary = module.audit_dataset(root)
            self.assertIn(
                "NEGATIVE_LABEL_NOT_EMPTY", "\n".join(summary.errors)
            )

    def test_positive_with_empty_label_is_rejected(self):
        module = audit_module()
        plan = self.plan(lambda item: item.sample_kind == "positive")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            record = create_record(root, plan, label_override="")
            write_manifest(root, [record])
            summary = module.audit_dataset(root)
            self.assertIn(
                "POSITIVE_LABEL_EMPTY", "\n".join(summary.errors)
            )

    def test_manifest_metadata_semantic_mismatch_is_rejected(self):
        module = audit_module()
        plan = self.plan(lambda item: item.sample_kind == "positive")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            record = create_record(
                root, plan, metadata_updates={"pose_mode": "inverted"}
            )
            write_manifest(root, [record])
            summary = module.audit_dataset(root)
            self.assertIn(
                "MANIFEST_METADATA_MISMATCH",
                "\n".join(summary.errors),
            )


class TestV3TrialQuota(unittest.TestCase):

    def build_dataset(self, root):
        plans = build_trial_plans(20260805)
        records = [create_record(root, plan) for plan in plans]
        write_manifest(root, records)
        return plans, records

    def test_exact_800_record_manifest_passes_quota(self):
        module = audit_module()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.build_dataset(root)
            summary = module.audit_dataset(root)
            self.assertTrue(summary.valid, summary.errors)
            self.assertIsNone(module.validate_trial_quota(summary))

    def test_one_missing_inverted_record_fails_quota(self):
        module = audit_module()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            plans, records = self.build_dataset(root)
            target = next(plan for plan in plans if plan.pose_mode == "inverted")
            metadata_path = (
                root
                / "metadata"
                / target.split
                / (target.sample_id + ".json")
            )
            metadata = json.loads(
                metadata_path.read_text(encoding="utf-8")
            )
            metadata["pose_mode"] = "upright"
            metadata_path.write_text(
                json.dumps(metadata), encoding="utf-8"
            )
            for record in records:
                if record["sample_id"] == target.sample_id:
                    record["pose_mode"] = "upright"
                    break
            write_manifest(root, records)

            summary = module.audit_dataset(root)
            self.assertTrue(summary.valid, summary.errors)
            with self.assertRaisesRegex(
                ValueError, "TRIAL_QUOTA_MISMATCH"
            ):
                module.validate_trial_quota(summary)


class TestTask9ConfigDefaults(unittest.TestCase):

    def test_yaml_and_launch_declare_trial_profile(self):
        package = Path(__file__).resolve().parents[1]
        yaml_text = (
            package / "config/mcb_synthetic_dataset.yaml"
        ).read_text(encoding="utf-8")
        launch_text = (
            package / "launch/mcb_synthetic_dataset.launch.py"
        ).read_text(encoding="utf-8")

        self.assertIn('plan_profile: "trial_800"', yaml_text)
        self.assertIn("train_ratio: 0.80", yaml_text)
        self.assertIn("val_ratio: 0.10", yaml_text)
        self.assertIn("test_ratio: 0.10", yaml_text)
        self.assertIn("extreme_depth_tolerance_m: 0.008", yaml_text)
        self.assertIn("industrial_model_whitelist:", yaml_text)
        normalized_launch = launch_text.replace('"', "'")
        self.assertIn(
            "('plan_profile', 'trial_800')",
            normalized_launch,
        )
        self.assertIn(
            "('rgb_augmentation_enabled', 'true')",
            normalized_launch,
        )


if __name__ == "__main__":
    unittest.main()

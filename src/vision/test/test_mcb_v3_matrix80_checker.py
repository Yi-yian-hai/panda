#!/usr/bin/env python3
"""Tests for the pure Matrix80 dataset checker."""

from copy import deepcopy
import json
from pathlib import Path
import sys
import tempfile
import unittest

import cv2
import numpy as np


PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from vision.mcb_synthetic.matrix80_check import (
    check_matrix80_dataset,
    load_matrix80_profile,
    validate_matrix80_sample,
)


PROFILE_PATH = (
    PACKAGE
    / "config"
    / "mcb_synthetic_matrix80.yaml"
)

POSITIVE_LABEL = (
    "0 0.30 0.30 0.60 0.30 "
    "0.60 0.60 0.30 0.60\n"
)

VISIBILITY = {
    "occlusion_mode": "extreme_depth_confirmed",
    "occluder_count": 2,
    "geometric_coverage_fraction": 0.95,
    "valid_depth_fraction": 0.80,
    "measured_visible_fraction": 0.10,
    "depth_tolerance_m": 0.008,
    "estimate_quality": "depth_confirmed",
}


def semantic_record(sample):
    return {
        "split": sample.get("split"),
        "sample_kind": sample.get("sample_kind"),
        "pose_mode": sample.get("pose_mode"),
        "negative_kind": sample.get("negative_kind"),
        "similar_object_source": sample.get(
            "similar_object_source"
        ),
    }


def write_manifest(root, records):
    path = root / "manifests" / "samples.jsonl"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        "".join(
            json.dumps(record, ensure_ascii=False) + "\n"
            for record in records
        ),
        encoding="utf-8",
    )


def rewrite_metadata(root, record, update):
    path = root / record["files"]["metadata"]
    metadata = json.loads(
        path.read_text(encoding="utf-8")
    )
    update(metadata)
    path.write_text(
        json.dumps(metadata),
        encoding="utf-8",
    )


def create_valid_dataset(root, profile):
    records = []
    image = np.zeros((64, 64, 3), dtype=np.uint8)
    depth = np.ones((64, 64), dtype=np.float32)

    for sample in profile["samples"]:
        sample_id = sample["sample_id"]
        split = sample["split"]

        files = {
            "image": "images/{0}/{1}.png".format(
                split,
                sample_id,
            ),
            "label": "labels/{0}/{1}.txt".format(
                split,
                sample_id,
            ),
            "depth": "depth/{0}/{1}.npy".format(
                split,
                sample_id,
            ),
            "metadata": "metadata/{0}/{1}.json".format(
                split,
                sample_id,
            ),
            "preview": "previews/{0}.png".format(
                sample_id
            ),
        }

        for relative in files.values():
            (root / relative).parent.mkdir(
                parents=True,
                exist_ok=True,
            )

        assert cv2.imwrite(
            str(root / files["image"]),
            image,
        )
        assert cv2.imwrite(
            str(root / files["preview"]),
            image,
        )
        np.save(
            root / files["depth"],
            depth,
        )

        label = (
            POSITIVE_LABEL
            if sample["sample_kind"] == "positive"
            else ""
        )
        (root / files["label"]).write_text(
            label,
            encoding="utf-8",
        )

        metadata = {
            "schema_version": 2,
            "sample_id": sample_id,
            **semantic_record(sample),
        }

        if sample.get("negative_kind") == "extreme_occlusion":
            metadata["visibility"] = dict(VISIBILITY)

        (root / files["metadata"]).write_text(
            json.dumps(metadata),
            encoding="utf-8",
        )

        records.append({
            "sample_id": sample_id,
            **semantic_record(sample),
            "files": files,
        })

    write_manifest(root, records)
    return records


def error_text(result):
    return "\n".join(result["errors"])


class Matrix80FixtureTestCase(unittest.TestCase):

    def setUp(self):
        self.profile = load_matrix80_profile(
            PROFILE_PATH
        )
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.records = create_valid_dataset(
            self.root,
            self.profile,
        )

    def tearDown(self):
        self.directory.cleanup()

    def result(self):
        return check_matrix80_dataset(
            self.root,
            self.profile,
        )

    def sample(self, predicate):
        return next(
            item
            for item in self.profile["samples"]
            if predicate(item)
        )

    def record(self, sample_id):
        return next(
            record
            for record in self.records
            if record["sample_id"] == sample_id
        )


class TestMatrix80ValidFixture(Matrix80FixtureTestCase):

    def test_valid_fixture_passes_and_writes_outputs(self):
        result = self.result()

        self.assertTrue(
            result["valid"],
            result["errors"],
        )
        self.assertEqual(
            result["record_count"],
            80,
        )
        self.assertTrue(
            (self.root / "matrix80_check.json").is_file()
        )
        self.assertTrue(
            (
                self.root
                / "matrix80_contact_sheet.png"
            ).is_file()
        )

    def test_single_sample_validation_passes(self):
        expected = self.profile["samples"][0]
        result = validate_matrix80_sample(
            self.root,
            expected,
        )
        self.assertTrue(
            result["valid"],
            result["errors"],
        )


class TestMatrix80ManifestFailures(Matrix80FixtureTestCase):

    def test_record_count_mismatch(self):
        write_manifest(
            self.root,
            self.records[:-1],
        )
        self.assertIn(
            "RECORD_COUNT_MISMATCH",
            error_text(self.result()),
        )

    def test_duplicate_sample_id(self):
        records = deepcopy(self.records)
        records[-1] = deepcopy(records[0])
        write_manifest(self.root, records)
        self.assertIn(
            "DUPLICATE_SAMPLE_ID",
            error_text(self.result()),
        )

    def test_sample_id_set_mismatch(self):
        records = deepcopy(self.records)
        records[0]["sample_id"] = "mcb_unexpected"
        write_manifest(self.root, records)
        self.assertIn(
            "SAMPLE_ID_SET_MISMATCH",
            error_text(self.result()),
        )

    def test_sample_semantic_mismatch(self):
        records = deepcopy(self.records)
        records[0]["split"] = "wrong"
        write_manifest(self.root, records)
        self.assertIn(
            "SAMPLE_SEMANTIC_MISMATCH",
            error_text(self.result()),
        )

    def test_sample_file_missing(self):
        path = (
            self.root
            / self.records[0]["files"]["image"]
        )
        path.unlink()
        self.assertIn(
            "SAMPLE_FILE_MISSING",
            error_text(self.result()),
        )


class TestMatrix80LabelFailures(Matrix80FixtureTestCase):

    def test_positive_label_empty(self):
        sample = self.sample(
            lambda item:
            item["sample_kind"] == "positive"
        )
        record = self.record(sample["sample_id"])
        (
            self.root
            / record["files"]["label"]
        ).write_bytes(b"")

        self.assertIn(
            "POSITIVE_LABEL_EMPTY",
            error_text(self.result()),
        )

    def test_negative_label_not_empty(self):
        sample = self.sample(
            lambda item:
            item["sample_kind"] == "hard_negative"
        )
        record = self.record(sample["sample_id"])
        (
            self.root
            / record["files"]["label"]
        ).write_text(
            POSITIVE_LABEL,
            encoding="utf-8",
        )

        self.assertIn(
            "NEGATIVE_LABEL_NOT_EMPTY",
            error_text(self.result()),
        )


class TestMatrix80QuotaFailures(Matrix80FixtureTestCase):

    def mutate_semantic(self, predicate, field, value):
        sample = self.sample(predicate)
        records = deepcopy(self.records)
        record = next(
            item
            for item in records
            if item["sample_id"] == sample["sample_id"]
        )
        record[field] = value
        write_manifest(self.root, records)

        rewrite_metadata(
            self.root,
            record,
            lambda metadata:
            metadata.__setitem__(field, value),
        )

    def test_split_counts_mismatch(self):
        self.mutate_semantic(
            lambda item: item["split"] == "train",
            "split",
            "val",
        )
        self.assertIn(
            "SPLIT_COUNTS_MISMATCH",
            error_text(self.result()),
        )

    def test_pose_counts_mismatch(self):
        self.mutate_semantic(
            lambda item:
            item.get("pose_mode") == "upright",
            "pose_mode",
            "sideways",
        )
        self.assertIn(
            "POSE_COUNTS_MISMATCH",
            error_text(self.result()),
        )

    def test_negative_counts_mismatch(self):
        self.mutate_semantic(
            lambda item:
            item.get("negative_kind")
            == "empty_scene",
            "negative_kind",
            "industrial_clutter",
        )
        self.assertIn(
            "NEGATIVE_COUNTS_MISMATCH",
            error_text(self.result()),
        )

    def test_similar_source_counts_mismatch(self):
        self.mutate_semantic(
            lambda item:
            item.get("similar_object_source")
            == "geometry",
            "similar_object_source",
            "industrial_model",
        )
        self.assertIn(
            "SIMILAR_SOURCE_COUNTS_MISMATCH",
            error_text(self.result()),
        )


class TestMatrix80ExtremeFailures(Matrix80FixtureTestCase):

    def test_extreme_visibility_fields_missing(self):
        sample = self.sample(
            lambda item:
            item.get("negative_kind")
            == "extreme_occlusion"
        )
        record = self.record(sample["sample_id"])

        rewrite_metadata(
            self.root,
            record,
            lambda metadata:
            metadata.pop("visibility", None),
        )

        self.assertIn(
            "EXTREME_VISIBILITY_FIELDS_MISSING",
            error_text(self.result()),
        )


if __name__ == "__main__":
    unittest.main()

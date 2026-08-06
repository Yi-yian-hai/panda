#!/usr/bin/env python3
"""Red tests for kind-specific MCB V3 dataset writing."""

import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.dataset_writer import DatasetWriter, SamplePayload


VALID_OBB = "0 0.1 0.1 0.2 0.1 0.2 0.2 0.1 0.2"


def make_payload(
    sample_kind,
    label_line,
    pose_mode=None,
    negative_kind=None,
):
    return SamplePayload(
        sample_id="mcb_000000",
        split="train",
        seed=7,
        scene_group_id="scene-000000",
        sample_kind=sample_kind,
        pose_mode=pose_mode,
        negative_kind=negative_kind,
        rgb_png=b"RGB",
        depth_npy=b"DEPTH",
        label_line=label_line,
        metadata={
            "sample_id": "mcb_000000",
            "sample_kind": sample_kind,
            "pose_mode": pose_mode,
            "negative_kind": negative_kind,
        },
        preview_png=b"PREVIEW",
    )


class TestDatasetWriterV3(unittest.TestCase):

    def test_positive_requires_nonempty_obb_label(self):
        with tempfile.TemporaryDirectory() as root:
            writer = DatasetWriter(root)
            with self.assertRaisesRegex(
                ValueError,
                "positive.*label",
            ):
                writer.write_sample(
                    make_payload(
                        "positive",
                        "",
                        pose_mode="upright",
                    )
                )

    def test_hard_negative_requires_empty_label(self):
        with tempfile.TemporaryDirectory() as root:
            writer = DatasetWriter(root)
            with self.assertRaisesRegex(
                ValueError,
                "hard_negative.*empty",
            ):
                writer.write_sample(
                    make_payload(
                        "hard_negative",
                        VALID_OBB,
                        negative_kind="empty_scene",
                    )
                )

    def test_hard_negative_writes_zero_byte_label(self):
        with tempfile.TemporaryDirectory() as root:
            writer = DatasetWriter(root)
            paths = writer.write_sample(
                make_payload(
                    "hard_negative",
                    "",
                    negative_kind="empty_scene",
                )
            )

            self.assertTrue(paths["label"].is_file())
            self.assertEqual(paths["label"].stat().st_size, 0)

            record = json.loads(
                (Path(root) / "manifests/samples.jsonl")
                .read_text(encoding="utf-8")
                .strip()
            )
            self.assertEqual(
                record["sample_kind"],
                "hard_negative",
            )
            self.assertEqual(
                record["negative_kind"],
                "empty_scene",
            )
            self.assertIsNone(record["pose_mode"])

    def test_positive_manifest_contains_pose_mode(self):
        with tempfile.TemporaryDirectory() as root:
            writer = DatasetWriter(root)
            writer.write_sample(
                make_payload(
                    "positive",
                    VALID_OBB,
                    pose_mode="sideways",
                )
            )

            record = json.loads(
                (Path(root) / "manifests/samples.jsonl")
                .read_text(encoding="utf-8")
                .strip()
            )
            self.assertEqual(record["sample_kind"], "positive")
            self.assertEqual(record["pose_mode"], "sideways")
            self.assertIsNone(record["negative_kind"])

    def test_unknown_sample_kind_is_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            writer = DatasetWriter(root)
            with self.assertRaisesRegex(
                ValueError,
                "invalid sample_kind",
            ):
                writer.write_sample(
                    make_payload(
                        "mystery",
                        "",
                    )
                )


if __name__ == "__main__":
    unittest.main()

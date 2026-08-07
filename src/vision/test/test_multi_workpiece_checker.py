import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.multi_workpiece_synthetic.checker import check_pilot_dataset, main as checker_main
from vision.multi_workpiece_synthetic.planning import build_pilot30_plans, plan_to_metadata
from vision.multi_workpiece_synthetic.writer import (
    MultiWorkpieceDatasetWriter, PilotSamplePayload)
from vision.workpiece_profile import load_workpiece_catalog

VISION = Path(__file__).parents[1]
CATALOG = load_workpiece_catalog(VISION / "config/workpiece_catalog.yaml")
ROOT_SEED = 20260807


def complete_dataset(root):
    writer = MultiWorkpieceDatasetWriter(root)
    ok, encoded = cv2.imencode(".png", np.full((40, 60, 3), 80, np.uint8))
    assert ok
    for plan in build_pilot30_plans(ROOT_SEED, CATALOG):
        paths = writer.paths_for(plan.sample_id, plan.split)
        artifacts = {
            name: str(path.relative_to(writer.root))
            for name, path in paths.items()
        }
        metadata = {
            "schema_version": 2,
            **plan_to_metadata(plan),
            "gazebo_model": CATALOG.get(plan.workpiece_id).gazebo.model,
            "artifacts": artifacts,
            "ground_truth_obb": {
                "class_id": plan.class_id,
                "corners_normalized": [[.2, .2], [.8, .2], [.8, .8], [.2, .8]],
            },
        }
        label = (
            f"{plan.class_id} 0.2 0.2 0.8 0.2 0.8 0.8 0.2 0.8")
        writer.write_sample(PilotSamplePayload(
            plan.sample_id, plan.split, plan.scene_seed,
            f"scene-{plan.sample_index:06d}", encoded.tobytes(), b"depth",
            label, metadata, encoded.tobytes()))
    return root


def test_checker_accepts_exact_complete_pilot30(tmp_path):
    complete_dataset(tmp_path)
    summary = check_pilot_dataset(tmp_path, ROOT_SEED, CATALOG)
    assert summary["valid"] is True
    assert summary["sample_count"] == 30
    assert summary["split_histogram"] == {"train": 24, "val": 3, "test": 3}
    assert summary["class_histogram"] == {"0": 10, "1": 10, "2": 10}
    assert summary["sample_ids"] == [f"mwv1_{index:06d}" for index in range(30)]


@pytest.mark.parametrize(("mutation", "reason"), [
    ("missing_image", "ARTIFACT_SET_MISMATCH"),
    ("zero_label", "LABEL_COUNT_INVALID"),
    ("two_labels", "LABEL_COUNT_INVALID"),
    ("wrong_class", "LABEL_CLASS_MISMATCH"),
    ("wrong_seed", "PLAN_METADATA_MISMATCH"),
    ("path_escape", "ARTIFACT_PATH_INVALID"),
    ("orphan", "ARTIFACT_SET_MISMATCH"),
])
def test_checker_rejects_corrupt_or_incomplete_dataset(tmp_path, mutation, reason):
    complete_dataset(tmp_path)
    plan = build_pilot30_plans(ROOT_SEED, CATALOG)[0]
    paths = MultiWorkpieceDatasetWriter(tmp_path).paths_for(plan.sample_id, plan.split)
    if mutation == "missing_image":
        paths["image"].unlink()
    elif mutation == "zero_label":
        paths["label"].write_text("")
    elif mutation == "two_labels":
        line = paths["label"].read_text()
        paths["label"].write_text(line + line)
    elif mutation == "wrong_class":
        fields = paths["label"].read_text().split()
        fields[0] = str((plan.class_id + 1) % 3)
        paths["label"].write_text(" ".join(fields) + "\n")
    elif mutation == "wrong_seed":
        metadata = json.loads(paths["metadata"].read_text())
        metadata["scene_seed"] += 1
        paths["metadata"].write_text(json.dumps(metadata))
    elif mutation == "path_escape":
        metadata = json.loads(paths["metadata"].read_text())
        metadata["artifacts"]["image"] = "../escape.png"
        paths["metadata"].write_text(json.dumps(metadata))
    elif mutation == "orphan":
        (tmp_path / "images/train/orphan.png").write_bytes(b"x")
    with pytest.raises(ValueError, match=reason):
        check_pilot_dataset(tmp_path, ROOT_SEED, CATALOG)


def test_checker_rejects_duplicate_manifest_id(tmp_path):
    complete_dataset(tmp_path)
    manifest = tmp_path / "manifests/samples.jsonl"
    first = manifest.read_text().splitlines()[0]
    manifest.write_text(manifest.read_text() + first + "\n")
    with pytest.raises(ValueError, match="DUPLICATE_SAMPLE_ID"):
        check_pilot_dataset(tmp_path, ROOT_SEED, CATALOG)


def test_checker_accepts_only_label_serialization_rounding_error(tmp_path):
    complete_dataset(tmp_path)
    plan = build_pilot30_plans(ROOT_SEED, CATALOG)[0]
    paths = MultiWorkpieceDatasetWriter(tmp_path).paths_for(
        plan.sample_id, plan.split)
    metadata = json.loads(paths["metadata"].read_text())
    metadata["ground_truth_obb"]["corners_normalized"][0][0] += 4e-9
    paths["metadata"].write_text(json.dumps(metadata))
    assert check_pilot_dataset(tmp_path, ROOT_SEED, CATALOG)["valid"] is True
    metadata["ground_truth_obb"]["corners_normalized"][0][0] += 1e-4
    paths["metadata"].write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match="LABEL_OBB_MISMATCH"):
        check_pilot_dataset(tmp_path, ROOT_SEED, CATALOG)


def test_checker_console_target_is_callable():
    assert callable(checker_main)

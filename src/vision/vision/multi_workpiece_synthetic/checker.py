"""Fail-closed structural and semantic checker for Pilot30 datasets."""

from collections import Counter
import json
import math
from pathlib import Path

from vision.mcb_synthetic.labels import parse_yolo_obb_line

from .planning import build_pilot30_plans, plan_to_metadata


_ARTIFACT_LAYOUT = {
    "image": ("images", ".png"),
    "label": ("labels", ".txt"),
    "depth": ("depth", ".npy"),
    "metadata": ("metadata", ".json"),
    "preview": ("previews", ".png"),
}


def _relative_artifacts(plan):
    result = {}
    for name, (directory, suffix) in _ARTIFACT_LAYOUT.items():
        if name == "preview":
            result[name] = f"{directory}/{plan.sample_id}{suffix}"
        else:
            result[name] = f"{directory}/{plan.split}/{plan.sample_id}{suffix}"
    return result


def _load_manifest(root):
    path = root / "manifests" / "samples.jsonl"
    if not path.is_file():
        raise ValueError("MANIFEST_MISSING")
    try:
        records = [
            json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError("MANIFEST_INVALID") from exc
    ids = [record.get("sample_id") for record in records]
    if len(ids) != len(set(ids)):
        raise ValueError("DUPLICATE_SAMPLE_ID")
    return records


def _actual_artifact_paths(root):
    paths = set()
    for name, (directory, suffix) in _ARTIFACT_LAYOUT.items():
        base = root / directory
        if not base.exists():
            continue
        for path in base.rglob(f"*{suffix}"):
            if path.is_file():
                paths.add(path.relative_to(root).as_posix())
    return paths


def _safe_relative(root, value):
    path = Path(str(value))
    if path.is_absolute() or ".." in path.parts:
        raise ValueError("ARTIFACT_PATH_INVALID")
    resolved = (root / path).resolve()
    try:
        resolved.relative_to(root)
    except ValueError as exc:
        raise ValueError("ARTIFACT_PATH_INVALID") from exc
    return path.as_posix()


def _obb_matches_serialized_label(metadata_corners, label_corners):
    try:
        values = tuple(
            tuple(float(value) for value in point)
            for point in metadata_corners)
    except (TypeError, ValueError):
        return False
    if len(values) != 4 or any(len(point) != 2 for point in values):
        return False
    return all(
        math.isfinite(actual)
        and math.isclose(actual, serialized, rel_tol=0.0, abs_tol=1e-8)
        for actual_point, serialized_point in zip(values, label_corners)
        for actual, serialized in zip(actual_point, serialized_point)
    )


def check_pilot_dataset(root, root_seed, catalog):
    """Validate an exact Pilot30 dataset and return a JSON-safe summary."""
    root = Path(root).expanduser().resolve()
    if not root.is_dir():
        raise ValueError("DATASET_ROOT_MISSING")
    plans = build_pilot30_plans(root_seed, catalog)
    by_id = {plan.sample_id: plan for plan in plans}
    records = _load_manifest(root)
    if len(records) != 30 or set(record.get("sample_id") for record in records) != set(by_id):
        raise ValueError("SAMPLE_SET_MISMATCH")

    expected_paths = {
        relative
        for plan in plans
        for relative in _relative_artifacts(plan).values()
    }
    if _actual_artifact_paths(root) != expected_paths:
        raise ValueError("ARTIFACT_SET_MISMATCH")

    records_by_id = {record["sample_id"]: record for record in records}
    for plan in plans:
        expected = _relative_artifacts(plan)
        record = records_by_id[plan.sample_id]
        if (
            record.get("split") != plan.split
            or int(record.get("seed", -1)) != plan.scene_seed
            or record.get("workpiece_id") != plan.workpiece_id
            or int(record.get("class_id", -1)) != plan.class_id
        ):
            raise ValueError("MANIFEST_PLAN_MISMATCH")
        files = record.get("files")
        if not isinstance(files, dict) or {
            name: _safe_relative(root, value) for name, value in files.items()
        } != expected:
            raise ValueError("ARTIFACT_PATH_INVALID")

        label_path = root / expected["label"]
        lines = [line for line in label_path.read_text(encoding="utf-8").splitlines()
                 if line.strip()]
        if len(lines) != 1:
            raise ValueError("LABEL_COUNT_INVALID")
        try:
            class_id, corners = parse_yolo_obb_line(lines[0])
        except ValueError as exc:
            raise ValueError("LABEL_INVALID") from exc
        if class_id != plan.class_id:
            raise ValueError("LABEL_CLASS_MISMATCH")

        try:
            metadata = json.loads(
                (root / expected["metadata"]).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError("METADATA_INVALID") from exc
        if metadata.get("schema_version") != 2 or any(
            metadata.get(name) != value
            for name, value in plan_to_metadata(plan).items()
        ):
            raise ValueError("PLAN_METADATA_MISMATCH")
        profile = catalog.get(plan.workpiece_id)
        if (
            metadata.get("gazebo_model") != profile.gazebo.model
            or metadata.get("class_id") != profile.class_id
            or metadata.get("class_name") != profile.class_name
            or metadata.get("workpiece_id") != profile.workpiece_id
        ):
            raise ValueError("PROFILE_METADATA_MISMATCH")
        artifacts = metadata.get("artifacts")
        if not isinstance(artifacts, dict) or {
            name: _safe_relative(root, value) for name, value in artifacts.items()
        } != expected:
            raise ValueError("ARTIFACT_PATH_INVALID")
        obb = metadata.get("ground_truth_obb", {})
        if obb.get("class_id") != class_id:
            raise ValueError("LABEL_CLASS_MISMATCH")
        if not _obb_matches_serialized_label(
                obb.get("corners_normalized"), corners):
            raise ValueError("LABEL_OBB_MISMATCH")

    split_counts = Counter(plan.split for plan in plans)
    class_counts = Counter(str(plan.class_id) for plan in plans)
    return {
        "valid": True,
        "sample_count": len(plans),
        "split_histogram": dict(split_counts),
        "class_histogram": dict(class_counts),
        "sample_ids": [plan.sample_id for plan in plans],
    }


def main(args=None):
    """CLI entry point that prints the machine-readable Pilot summary."""
    import argparse
    parser = argparse.ArgumentParser(description="Check an exact Pilot30 dataset")
    parser.add_argument("root")
    parser.add_argument("--root-seed", type=int, required=True)
    parser.add_argument("--catalog")
    options = parser.parse_args(args)
    if options.catalog:
        catalog_path = Path(options.catalog)
    else:
        try:
            from ament_index_python.packages import get_package_share_directory
        except ImportError as exc:
            raise RuntimeError(
                "--catalog is required outside an installed ROS environment") from exc
        catalog_path = (
            Path(get_package_share_directory("vision"))
            / "config" / "workpiece_catalog.yaml")
    from vision.workpiece_profile import load_workpiece_catalog
    summary = check_pilot_dataset(
        options.root, options.root_seed, load_workpiece_catalog(catalog_path))
    print(json.dumps(summary, sort_keys=True))
    return 0

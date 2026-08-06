#!/usr/bin/env python3
"""Validate the exact MCB V3 16-sample functional matrix."""

from collections import Counter
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from vision.mcb_synthetic.dataset_writer import DatasetWriter
from vision.mcb_synthetic.labels import parse_yolo_obb_line


EXPECTED = {
    "mcb_000004": ("test", "positive", "upright", None, None),
    "mcb_000005": ("train", "positive", "upright", None, None),
    "mcb_000006": ("val", "positive", "upright", None, None),
    "mcb_000001": ("train", "positive", "sideways", None, None),
    "mcb_000003": ("train", "positive", "sideways", None, None),
    "mcb_000024": ("train", "positive", "inverted", None, None),
    "mcb_000012": ("train", "hard_negative", None, "empty_scene", None),
    "mcb_000037": ("train", "hard_negative", None, "empty_scene", None),
    "mcb_000000": ("train", "hard_negative", None, "industrial_clutter", None),
    "mcb_000010": ("train", "hard_negative", None, "industrial_clutter", None),
    "mcb_000095": ("val", "hard_negative", None, "similar_object", "geometry"),
    "mcb_000103": ("train", "hard_negative", None, "similar_object", "geometry"),
    "mcb_000082": ("train", "hard_negative", None, "similar_object", "industrial_model"),
    "mcb_000116": ("train", "hard_negative", None, "similar_object", "industrial_model"),
    "mcb_000002": ("train", "hard_negative", None, "extreme_occlusion", None),
    "mcb_000078": ("val", "hard_negative", None, "extreme_occlusion", None),
}

EXPECTED_SPLITS = {"train": 12, "val": 3, "test": 1}
EXPECTED_POSES = {"upright": 3, "sideways": 2, "inverted": 1}
EXPECTED_NEGATIVES = {
    "empty_scene": 2,
    "industrial_clutter": 2,
    "similar_object": 4,
    "extreme_occlusion": 2,
}
EXPECTED_SOURCES = {"geometry": 2, "industrial_model": 2}


def error(errors, code, detail):
    errors.append("{0}: {1}".format(code, detail))


def load_manifest(root, errors):
    path = root / "manifests" / "samples.jsonl"
    if not path.is_file():
        error(errors, "MANIFEST_MISSING", path)
        return []

    records = []
    for line_number, line in enumerate(
        path.read_text(encoding="utf-8").splitlines(), 1
    ):
        if not line.strip():
            continue
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError as exc:
            error(
                errors,
                "MANIFEST_INVALID",
                "line {0}: {1}".format(line_number, exc),
            )
    return records


def resolve_file(root, record, name, errors):
    relative = record.get("files", {}).get(name)
    if not isinstance(relative, str) or not relative:
        error(
            errors,
            "MANIFEST_PATH_MISSING",
            "{0} {1}".format(record.get("sample_id"), name),
        )
        return None

    path = (root / relative).resolve()
    try:
        path.relative_to(root)
    except ValueError:
        error(errors, "MANIFEST_PATH_ESCAPE", relative)
        return None

    if not path.is_file():
        error(errors, "MISSING_FILE", relative)
        return None
    return path


def make_contact_sheet(root, rows, errors):
    tiles = []
    tile_width = 480
    tile_height = 360

    for sample_id, preview_path, caption in rows:
        image = cv2.imread(str(preview_path), cv2.IMREAD_COLOR)
        if image is None:
            error(errors, "PREVIEW_INVALID", sample_id)
            continue

        scale = min(
            tile_width / float(image.shape[1]),
            (tile_height - 36) / float(image.shape[0]),
        )
        resized = cv2.resize(
            image,
            (
                max(1, int(round(image.shape[1] * scale))),
                max(1, int(round(image.shape[0] * scale))),
            ),
        )
        tile = np.zeros((tile_height, tile_width, 3), dtype=np.uint8)
        x = (tile_width - resized.shape[1]) // 2
        y = 36 + (tile_height - 36 - resized.shape[0]) // 2
        tile[y:y + resized.shape[0], x:x + resized.shape[1]] = resized
        cv2.putText(
            tile,
            caption,
            (8, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        tiles.append(tile)

    if len(tiles) != 16:
        return None

    rows_image = []
    for start in range(0, 16, 4):
        rows_image.append(np.hstack(tiles[start:start + 4]))
    sheet = np.vstack(rows_image)
    output = root / "matrix16_contact_sheet.png"
    if not cv2.imwrite(str(output), sheet):
        error(errors, "CONTACT_SHEET_WRITE_FAILED", output)
        return None
    return output


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if len(args) != 1:
        print("用法：check_mcb_v3_matrix16.py DATASET_ROOT")
        return 2

    root = Path(args[0]).expanduser().resolve()
    errors = []
    records = load_manifest(root, errors)

    if len(records) != 16:
        error(errors, "RECORD_COUNT_MISMATCH", len(records))

    sample_ids = [str(record.get("sample_id", "")) for record in records]
    if len(sample_ids) != len(set(sample_ids)):
        error(errors, "DUPLICATE_SAMPLE_ID", sample_ids)

    actual_ids = set(sample_ids)
    expected_ids = set(EXPECTED)
    if actual_ids != expected_ids:
        error(
            errors,
            "SAMPLE_ID_SET_MISMATCH",
            {
                "missing": sorted(expected_ids - actual_ids),
                "unexpected": sorted(actual_ids - expected_ids),
            },
        )

    split_counts = Counter()
    pose_counts = Counter()
    negative_counts = Counter()
    similar_source_counts = Counter()
    kind_counts = Counter()
    contact_rows = []

    for record in records:
        sample_id = str(record.get("sample_id", ""))
        expected = EXPECTED.get(sample_id)
        if expected is None:
            continue

        split, kind, pose_mode, negative_kind, similar_source = expected

        actual_tuple = (
            record.get("split"),
            record.get("sample_kind"),
            record.get("pose_mode"),
            record.get("negative_kind"),
        )
        expected_tuple = (split, kind, pose_mode, negative_kind)
        if actual_tuple != expected_tuple:
            error(
                errors,
                "MANIFEST_SEMANTIC_MISMATCH",
                "{0}: expected={1}, actual={2}".format(
                    sample_id, expected_tuple, actual_tuple
                ),
            )

        paths = {
            name: resolve_file(root, record, name, errors)
            for name in ("image", "label", "depth", "metadata", "preview")
        }
        if paths["metadata"] is None or paths["label"] is None:
            continue

        try:
            metadata = json.loads(
                paths["metadata"].read_text(encoding="utf-8")
            )
        except (OSError, json.JSONDecodeError) as exc:
            error(errors, "METADATA_INVALID", "{0}: {1}".format(sample_id, exc))
            continue

        if metadata.get("schema_version") != 2:
            error(errors, "SCHEMA_VERSION_INVALID", sample_id)

        for field in (
            "sample_id",
            "split",
            "seed",
            "scene_group_id",
            "sample_kind",
            "pose_mode",
            "negative_kind",
        ):
            if metadata.get(field) != record.get(field):
                error(
                    errors,
                    "MANIFEST_METADATA_MISMATCH",
                    "{0}: {1}".format(sample_id, field),
                )

        metadata_source = metadata.get("similar_object_source")
        if similar_source is not None and metadata_source != similar_source:
            error(
                errors,
                "SIMILAR_SOURCE_MISMATCH",
                "{0}: expected={1}, actual={2}".format(
                    sample_id, similar_source, metadata_source
                ),
            )

        label_bytes = paths["label"].read_bytes()
        if kind == "positive":
            if not label_bytes.strip():
                error(errors, "POSITIVE_LABEL_EMPTY", sample_id)
            else:
                lines = [
                    line
                    for line in label_bytes.decode("utf-8").splitlines()
                    if line.strip()
                ]
                if len(lines) != 1:
                    error(errors, "POSITIVE_LABEL_COUNT_INVALID", sample_id)
                else:
                    try:
                        class_id, unused_corners = parse_yolo_obb_line(lines[0])
                        if class_id != 0:
                            raise ValueError("class_id must equal zero")
                    except ValueError as exc:
                        error(
                            errors,
                            "POSITIVE_LABEL_INVALID",
                            "{0}: {1}".format(sample_id, exc),
                        )
        else:
            if len(label_bytes) != 0:
                error(errors, "NEGATIVE_LABEL_NOT_ZERO_BYTES", sample_id)

        if negative_kind == "extreme_occlusion":
            visibility = metadata.get("visibility", {})
            checks = (
                (
                    visibility.get("occlusion_mode") == "extreme_depth_confirmed",
                    "occlusion_mode",
                ),
                (
                    2 <= int(visibility.get("occluder_count", -1)) <= 3,
                    "occluder_count",
                ),
                (
                    0.90
                    <= float(
                        visibility.get(
                            "geometric_coverage_fraction", -1.0
                        )
                    )
                    <= 0.98,
                    "geometric_coverage_fraction",
                ),
                (
                    float(
                        visibility.get("valid_depth_fraction", -1.0)
                    )
                    >= 0.60,
                    "valid_depth_fraction",
                ),
                (
                    float(
                        visibility.get(
                            "measured_visible_fraction", 1.0
                        )
                    )
                    < 0.15,
                    "measured_visible_fraction",
                ),
                (
                    abs(
                        float(
                            visibility.get("depth_tolerance_m", -1.0)
                        )
                        - 0.008
                    )
                    <= 1e-12,
                    "depth_tolerance_m",
                ),
                (
                    visibility.get("estimate_quality")
                    == "depth_confirmed",
                    "estimate_quality",
                ),
            )
            for passed, field in checks:
                if not passed:
                    error(
                        errors,
                        "EXTREME_THRESHOLD_INVALID",
                        "{0}: {1}".format(sample_id, field),
                    )

        split_counts[split] += 1
        kind_counts[kind] += 1
        if pose_mode is not None:
            pose_counts[pose_mode] += 1
        if negative_kind is not None:
            negative_counts[negative_kind] += 1
        if similar_source is not None:
            similar_source_counts[similar_source] += 1

        if paths["preview"] is not None:
            subtype = pose_mode or negative_kind
            if similar_source is not None:
                subtype = subtype + "/" + similar_source
            contact_rows.append(
                (
                    sample_id,
                    paths["preview"],
                    "{0} {1} {2}".format(sample_id, split, subtype),
                )
            )

    if dict(split_counts) != EXPECTED_SPLITS:
        error(errors, "SPLIT_COUNTS_MISMATCH", dict(split_counts))
    if dict(pose_counts) != EXPECTED_POSES:
        error(errors, "POSE_COUNTS_MISMATCH", dict(pose_counts))
    if dict(negative_counts) != EXPECTED_NEGATIVES:
        error(errors, "NEGATIVE_COUNTS_MISMATCH", dict(negative_counts))
    if dict(similar_source_counts) != EXPECTED_SOURCES:
        error(
            errors,
            "SIMILAR_SOURCE_COUNTS_MISMATCH",
            dict(similar_source_counts),
        )
    if dict(kind_counts) != {"positive": 6, "hard_negative": 10}:
        error(errors, "KIND_COUNTS_MISMATCH", dict(kind_counts))

    incomplete = DatasetWriter(root).find_incomplete_samples()
    if incomplete:
        error(errors, "INCOMPLETE_SAMPLES", list(incomplete))

    contact_rows.sort(key=lambda row: row[0])
    contact_sheet = make_contact_sheet(root, contact_rows, errors)

    summary = {
        "valid": not errors,
        "dataset_root": str(root),
        "record_count": len(records),
        "sample_ids": sorted(actual_ids),
        "split_counts": dict(split_counts),
        "kind_counts": dict(kind_counts),
        "pose_counts": dict(pose_counts),
        "negative_counts": dict(negative_counts),
        "similar_source_counts": dict(similar_source_counts),
        "incomplete_samples": list(incomplete),
        "contact_sheet": (
            str(contact_sheet) if contact_sheet is not None else None
        ),
        "errors": errors,
    }

    output = root / "matrix16_check.json"
    output.write_text(
        json.dumps(
            summary,
            ensure_ascii=False,
            allow_nan=False,
            indent=2,
            sort_keys=True,
        )
        + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            summary,
            ensure_ascii=False,
            indent=2,
            sort_keys=True,
        )
    )
    return 0 if not errors else 1


if __name__ == "__main__":
    raise SystemExit(main())

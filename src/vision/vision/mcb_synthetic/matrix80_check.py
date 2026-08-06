"""Pure Matrix80 sample and dataset validation helpers."""

from collections import Counter
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from vision.mcb_synthetic.labels import parse_yolo_obb_line


SEMANTIC_FIELDS = (
    "split",
    "sample_kind",
    "pose_mode",
    "negative_kind",
    "similar_object_source",
)

REQUIRED_FILES = (
    "image",
    "label",
    "depth",
    "metadata",
    "preview",
)

EXTREME_VISIBILITY_FIELDS = (
    "occlusion_mode",
    "occluder_count",
    "geometric_coverage_fraction",
    "valid_depth_fraction",
    "measured_visible_fraction",
    "depth_tolerance_m",
    "estimate_quality",
)


def _error(errors, code, detail):
    errors.append("{0}: {1}".format(code, detail))


def load_matrix80_profile(path):
    """Load a Matrix80 YAML profile."""

    profile_path = Path(path).expanduser().resolve()

    try:
        profile = yaml.safe_load(
            profile_path.read_text(encoding="utf-8")
        )
    except OSError as exc:
        raise ValueError(
            "MATRIX80_PROFILE_READ_FAILED: {0}".format(exc)
        ) from exc
    except yaml.YAMLError as exc:
        raise ValueError(
            "MATRIX80_PROFILE_INVALID: {0}".format(exc)
        ) from exc

    if not isinstance(profile, dict):
        raise ValueError("MATRIX80_PROFILE_INVALID: root must be a mapping")

    samples = profile.get("samples")
    if not isinstance(samples, list):
        raise ValueError("MATRIX80_PROFILE_INVALID: samples must be a list")

    return profile


def _load_manifest(root, errors):
    path = root / "manifests" / "samples.jsonl"

    if not path.is_file():
        _error(errors, "MANIFEST_MISSING", path)
        return []

    records = []

    for line_number, line in enumerate(
        path.read_text(encoding="utf-8").splitlines(),
        1,
    ):
        if not line.strip():
            continue

        try:
            record = json.loads(line)
        except json.JSONDecodeError as exc:
            _error(
                errors,
                "MANIFEST_INVALID",
                "line {0}: {1}".format(line_number, exc),
            )
            continue

        if not isinstance(record, dict):
            _error(
                errors,
                "MANIFEST_INVALID",
                "line {0}: record must be an object".format(
                    line_number
                ),
            )
            continue

        records.append(record)

    return records


def _expected_map(profile):
    expected = {}

    for item in profile.get("samples", []):
        if not isinstance(item, dict):
            continue

        sample_id = str(item.get("sample_id", ""))

        if sample_id:
            expected[sample_id] = item

    return expected


def _resolve_file(root, record, name, errors):
    sample_id = str(record.get("sample_id", ""))
    relative = record.get("files", {}).get(name)

    if not isinstance(relative, str) or not relative:
        _error(
            errors,
            "SAMPLE_FILE_MISSING",
            "{0}: {1}".format(sample_id, name),
        )
        return None

    path = (root / relative).resolve()

    try:
        path.relative_to(root)
    except ValueError:
        _error(
            errors,
            "SAMPLE_PATH_ESCAPE",
            "{0}: {1}".format(sample_id, relative),
        )
        return None

    if not path.is_file():
        _error(
            errors,
            "SAMPLE_FILE_MISSING",
            "{0}: {1}".format(sample_id, relative),
        )
        return None

    return path


def _read_metadata(path, errors, sample_id):
    if path is None:
        return None

    try:
        metadata = json.loads(
            path.read_text(encoding="utf-8")
        )
    except (OSError, json.JSONDecodeError) as exc:
        _error(
            errors,
            "METADATA_INVALID",
            "{0}: {1}".format(sample_id, exc),
        )
        return None

    if not isinstance(metadata, dict):
        _error(
            errors,
            "METADATA_INVALID",
            "{0}: root must be an object".format(sample_id),
        )
        return None

    return metadata


def _validate_semantics(expected, actual, errors, sample_id, source):
    for field in SEMANTIC_FIELDS:
        expected_value = expected.get(field)
        actual_value = actual.get(field)

        if actual_value != expected_value:
            _error(
                errors,
                "SAMPLE_SEMANTIC_MISMATCH",
                (
                    "{0}: {1}.{2} expected={3!r} actual={4!r}"
                ).format(
                    sample_id,
                    source,
                    field,
                    expected_value,
                    actual_value,
                ),
            )


def _validate_extreme_visibility(metadata, errors, sample_id):
    visibility = metadata.get("visibility")

    if not isinstance(visibility, dict):
        _error(
            errors,
            "EXTREME_VISIBILITY_FIELDS_MISSING",
            "{0}: visibility".format(sample_id),
        )
        return

    missing = [
        field
        for field in EXTREME_VISIBILITY_FIELDS
        if field not in visibility
    ]

    if missing:
        _error(
            errors,
            "EXTREME_VISIBILITY_FIELDS_MISSING",
            "{0}: {1}".format(sample_id, ",".join(missing)),
        )
        return

    try:
        valid = (
            visibility["occlusion_mode"]
            == "extreme_depth_confirmed"
            and 2 <= int(visibility["occluder_count"]) <= 3
            and 0.90
            <= float(
                visibility["geometric_coverage_fraction"]
            )
            <= 0.98
            and float(visibility["valid_depth_fraction"])
            >= 0.60
            and float(
                visibility["measured_visible_fraction"]
            )
            < 0.15
            and abs(
                float(visibility["depth_tolerance_m"])
                - 0.008
            )
            <= 1e-12
            and visibility["estimate_quality"]
            == "depth_confirmed"
        )
    except (TypeError, ValueError):
        valid = False

    if not valid:
        _error(
            errors,
            "EXTREME_VISIBILITY_INVALID",
            sample_id,
        )


def validate_matrix80_sample(root, expected, records=None):
    """Validate one expected Matrix80 sample."""

    dataset_root = Path(root).expanduser().resolve()
    errors = []

    if records is None:
        records = _load_manifest(dataset_root, errors)

    sample_id = str(expected.get("sample_id", ""))
    matches = [
        record
        for record in records
        if str(record.get("sample_id", "")) == sample_id
    ]

    if len(matches) != 1:
        _error(
            errors,
            "MANIFEST_SAMPLE_MISSING",
            "{0}: count={1}".format(
                sample_id,
                len(matches),
            ),
        )

        return {
            "valid": False,
            "sample_id": sample_id,
            "sample_index": expected.get("sample_index"),
            "errors": errors,
            "files": {},
        }

    record = matches[0]
    _validate_semantics(
        expected,
        record,
        errors,
        sample_id,
        "manifest",
    )

    paths = {
        name: _resolve_file(
            dataset_root,
            record,
            name,
            errors,
        )
        for name in REQUIRED_FILES
    }

    metadata = _read_metadata(
        paths["metadata"],
        errors,
        sample_id,
    )

    if metadata is not None:
        if metadata.get("schema_version") != 2:
            _error(
                errors,
                "SCHEMA_VERSION_MISMATCH",
                "{0}: {1!r}".format(
                    sample_id,
                    metadata.get("schema_version"),
                ),
            )

        if metadata.get("sample_id") != sample_id:
            _error(
                errors,
                "SAMPLE_SEMANTIC_MISMATCH",
                "{0}: metadata.sample_id".format(sample_id),
            )

        _validate_semantics(
            expected,
            metadata,
            errors,
            sample_id,
            "metadata",
        )

        if expected.get("negative_kind") == "extreme_occlusion":
            _validate_extreme_visibility(
                metadata,
                errors,
                sample_id,
            )

    label_path = paths["label"]

    if label_path is not None:
        label_bytes = label_path.read_bytes()

        if expected.get("sample_kind") == "positive":
            if not label_bytes.strip():
                _error(
                    errors,
                    "POSITIVE_LABEL_EMPTY",
                    sample_id,
                )
            else:
                lines = [
                    line.strip()
                    for line in label_path.read_text(
                        encoding="utf-8"
                    ).splitlines()
                    if line.strip()
                ]

                if not lines:
                    _error(
                        errors,
                        "POSITIVE_LABEL_EMPTY",
                        sample_id,
                    )
                else:
                    try:
                        class_id, unused_corners = (
                            parse_yolo_obb_line(lines[0])
                        )
                        if class_id != 0:
                            raise ValueError(
                                "class_id must equal zero"
                            )
                    except ValueError as exc:
                        _error(
                            errors,
                            "POSITIVE_LABEL_INVALID",
                            "{0}: {1}".format(
                                sample_id,
                                exc,
                            ),
                        )
        elif label_bytes:
            _error(
                errors,
                "NEGATIVE_LABEL_NOT_EMPTY",
                sample_id,
            )

    return {
        "valid": not errors,
        "sample_id": sample_id,
        "sample_index": expected.get("sample_index"),
        "split": expected.get("split"),
        "sample_kind": expected.get("sample_kind"),
        "pose_mode": expected.get("pose_mode"),
        "negative_kind": expected.get("negative_kind"),
        "similar_object_source": expected.get(
            "similar_object_source"
        ),
        "errors": errors,
        "files": {
            name: (
                str(path)
                if path is not None
                else None
            )
            for name, path in paths.items()
        },
    }


def _compare_count(errors, code, actual, expected):
    if Counter(actual) != Counter(expected):
        _error(
            errors,
            code,
            {
                "expected": dict(expected),
                "actual": dict(actual),
            },
        )


def write_matrix80_contact_sheet(root, result):
    """Write an 8-column by 10-row preview contact sheet."""

    dataset_root = Path(root).expanduser().resolve()
    rows = sorted(
        result.get("sample_results", []),
        key=lambda item: int(item.get("sample_index", -1)),
    )

    if len(rows) != 80:
        raise ValueError(
            "CONTACT_SHEET_SAMPLE_COUNT: {0}".format(
                len(rows)
            )
        )

    tile_width = 240
    tile_height = 180
    caption_height = 38
    tiles = []

    for item in rows:
        preview_path = item.get("files", {}).get("preview")
        image = (
            cv2.imread(preview_path, cv2.IMREAD_COLOR)
            if preview_path
            else None
        )

        if image is None:
            raise ValueError(
                "CONTACT_SHEET_PREVIEW_INVALID: {0}".format(
                    item.get("sample_id")
                )
            )

        usable_height = tile_height - caption_height
        scale = min(
            tile_width / float(image.shape[1]),
            usable_height / float(image.shape[0]),
        )
        resized = cv2.resize(
            image,
            (
                max(1, int(round(image.shape[1] * scale))),
                max(1, int(round(image.shape[0] * scale))),
            ),
        )

        tile = np.zeros(
            (tile_height, tile_width, 3),
            dtype=np.uint8,
        )
        x = (tile_width - resized.shape[1]) // 2
        y = caption_height + (
            usable_height - resized.shape[0]
        ) // 2
        tile[
            y:y + resized.shape[0],
            x:x + resized.shape[1],
        ] = resized

        subtype = (
            item.get("pose_mode")
            or item.get("negative_kind")
            or "unknown"
        )
        source = item.get("similar_object_source")

        if source is not None:
            subtype = "{0}/{1}".format(subtype, source)

        caption = "{0} {1} {2}".format(
            item.get("sample_id"),
            item.get("split"),
            subtype,
        )

        cv2.putText(
            tile,
            caption,
            (5, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.38,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        tiles.append(tile)

    sheet_rows = [
        np.hstack(tiles[start:start + 8])
        for start in range(0, 80, 8)
    ]
    sheet = np.vstack(sheet_rows)
    output = dataset_root / "matrix80_contact_sheet.png"

    if not cv2.imwrite(str(output), sheet):
        raise ValueError(
            "CONTACT_SHEET_WRITE_FAILED: {0}".format(
                output
            )
        )

    return output


def write_matrix80_report(root, result):
    """Write matrix80_check.json for both passing and failing checks."""

    dataset_root = Path(root).expanduser().resolve()
    output = dataset_root / "matrix80_check.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        json.dumps(
            result,
            ensure_ascii=False,
            allow_nan=False,
            indent=2,
            sort_keys=True,
        )
        + "\n",
        encoding="utf-8",
    )
    return output


def check_matrix80_dataset(root, profile):
    """Validate all records and exact Matrix80 quotas."""

    dataset_root = Path(root).expanduser().resolve()
    errors = []
    records = _load_manifest(dataset_root, errors)
    expected_by_id = _expected_map(profile)

    expected_ids = set(expected_by_id)
    sample_ids = [
        str(record.get("sample_id", ""))
        for record in records
    ]
    actual_ids = set(sample_ids)

    if len(records) != 80:
        _error(
            errors,
            "RECORD_COUNT_MISMATCH",
            {
                "expected": 80,
                "actual": len(records),
            },
        )

    if len(sample_ids) != len(set(sample_ids)):
        _error(
            errors,
            "DUPLICATE_SAMPLE_ID",
            sample_ids,
        )

    if actual_ids != expected_ids:
        _error(
            errors,
            "SAMPLE_ID_SET_MISMATCH",
            {
                "missing": sorted(expected_ids - actual_ids),
                "unexpected": sorted(actual_ids - expected_ids),
            },
        )

    sample_results = []

    for expected in profile.get("samples", []):
        result = validate_matrix80_sample(
            dataset_root,
            expected,
            records=records,
        )
        sample_results.append(result)
        errors.extend(result["errors"])

    relevant_records = [
        record
        for record in records
        if str(record.get("sample_id", ""))
        in expected_ids
    ]

    split_counts = Counter(
        record.get("split")
        for record in relevant_records
    )
    pose_counts = Counter(
        record.get("pose_mode")
        for record in relevant_records
        if record.get("sample_kind") == "positive"
    )
    negative_counts = Counter(
        record.get("negative_kind")
        for record in relevant_records
        if record.get("sample_kind") == "hard_negative"
    )
    similar_source_counts = Counter(
        record.get("similar_object_source")
        for record in relevant_records
        if record.get("negative_kind") == "similar_object"
    )

    expected_summary = profile.get("expected", {})

    _compare_count(
        errors,
        "SPLIT_COUNTS_MISMATCH",
        split_counts,
        expected_summary.get("split_counts", {}),
    )
    _compare_count(
        errors,
        "POSE_COUNTS_MISMATCH",
        pose_counts,
        expected_summary.get("pose_counts", {}),
    )
    _compare_count(
        errors,
        "NEGATIVE_COUNTS_MISMATCH",
        negative_counts,
        expected_summary.get("negative_counts", {}),
    )
    _compare_count(
        errors,
        "SIMILAR_SOURCE_COUNTS_MISMATCH",
        similar_source_counts,
        expected_summary.get(
            "similar_source_counts",
            {},
        ),
    )

    result = {
        "valid": False,
        "dataset_root": str(dataset_root),
        "record_count": len(records),
        "sample_ids": sorted(actual_ids),
        "split_counts": dict(split_counts),
        "pose_counts": dict(pose_counts),
        "negative_counts": dict(negative_counts),
        "similar_source_counts": dict(
            similar_source_counts
        ),
        "sample_results": sample_results,
        "contact_sheet": None,
        "errors": errors,
    }

    try:
        contact_sheet = write_matrix80_contact_sheet(
            dataset_root,
            result,
        )
        result["contact_sheet"] = str(contact_sheet)
    except ValueError as exc:
        _error(
            errors,
            "CONTACT_SHEET_FAILED",
            exc,
        )

    result["valid"] = not errors
    result["report"] = str(
        dataset_root / "matrix80_check.json"
    )
    write_matrix80_report(dataset_root, result)

    return result

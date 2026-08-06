"""MCB V3 dataset semantic audit and exact trial quota validation."""

from dataclasses import dataclass
import json
from pathlib import Path

from .dataset_writer import SAMPLE_ID_PATTERN, SPLITS, ensure_json_finite
from .labels import parse_yolo_obb_line
from .planning import TRIAL_BUCKETS


POSITIVE_MODES = ("upright", "sideways", "inverted")
NEGATIVE_KINDS = (
    "empty_scene",
    "industrial_clutter",
    "similar_object",
    "extreme_occlusion",
)
SIMILAR_SOURCES = ("geometry", "industrial_model")
REQUIRED_FILES = ("image", "label", "depth", "metadata", "preview")


def _bucket_key(split, sample_kind, subtype):
    return "{0}|{1}|{2}".format(split, sample_kind, subtype)


@dataclass(frozen=True)
class AuditSummary:
    """Immutable structural and semantic audit result."""

    valid: bool
    errors: tuple
    sample_count: int
    split_counts: dict
    sample_kind_counts: dict
    pose_counts: dict
    negative_counts: dict
    similar_source_counts: dict
    bucket_counts: dict
    schema_version: int = 2

    def as_dict(self):
        return {
            "schema_version": self.schema_version,
            "valid": self.valid,
            "sample_count": self.sample_count,
            "split_counts": dict(self.split_counts),
            "sample_kind_counts": dict(self.sample_kind_counts),
            "pose_counts": dict(self.pose_counts),
            "negative_counts": dict(self.negative_counts),
            "similar_source_counts": dict(self.similar_source_counts),
            "bucket_counts": dict(self.bucket_counts),
            "error_count": len(self.errors),
            "errors": list(self.errors),
        }


def _load_manifest(path, errors):
    if not path.is_file():
        errors.append("MANIFEST_MISSING: {0}".format(path))
        return ()

    records = []
    for line_number, line in enumerate(
        path.read_text(encoding="utf-8").splitlines(), 1
    ):
        if not line.strip():
            continue
        try:
            record = json.loads(line)
            ensure_json_finite(record)
        except (json.JSONDecodeError, ValueError) as exc:
            errors.append(
                "MANIFEST_INVALID line {0}: {1}".format(line_number, exc)
            )
            continue
        records.append(record)
    return tuple(records)


def _safe_manifest_path(root, relative, sample_id, name, errors):
    if not isinstance(relative, str) or not relative:
        errors.append(
            "MANIFEST_PATH_MISSING {0}: {1}".format(sample_id, name)
        )
        return None

    candidate = (root / relative).resolve()
    try:
        candidate.relative_to(root)
    except ValueError:
        errors.append(
            "MANIFEST_PATH_ESCAPE {0}: {1}".format(sample_id, name)
        )
        return None

    if not candidate.is_file():
        errors.append(
            "MANIFEST_PATH_NOT_FOUND {0}: {1}".format(sample_id, name)
        )
        return None
    return candidate


def audit_dataset(dataset_root):
    """Audit V3 files and semantics without mutating the dataset."""

    root = Path(dataset_root).expanduser().resolve()
    errors = []
    records = _load_manifest(root / "manifests" / "samples.jsonl", errors)
    if not records:
        errors.append("DATASET_EMPTY")

    sample_ids = [str(record.get("sample_id", "")) for record in records]
    seen = set()
    for sample_id in sample_ids:
        if sample_id in seen:
            errors.append("DUPLICATE_SAMPLE_ID: {0}".format(sample_id))
        seen.add(sample_id)

    split_counts = {split: 0 for split in SPLITS}
    sample_kind_counts = {"positive": 0, "hard_negative": 0}
    pose_counts = {mode: 0 for mode in POSITIVE_MODES}
    negative_counts = {kind: 0 for kind in NEGATIVE_KINDS}
    similar_source_counts = {source: 0 for source in SIMILAR_SOURCES}
    bucket_counts = {}

    for record in records:
        sample_id = str(record.get("sample_id", ""))
        split = str(record.get("split", ""))
        sample_kind = record.get("sample_kind")
        pose_mode = record.get("pose_mode")
        negative_kind = record.get("negative_kind")

        if not SAMPLE_ID_PATTERN.fullmatch(sample_id):
            errors.append("SAMPLE_ID_INVALID: {0}".format(sample_id))
        if split not in SPLITS:
            errors.append("SPLIT_INVALID: {0}".format(sample_id))
            continue

        split_counts[split] += 1
        paths = {}
        manifest_files = record.get("files", {})
        for name in REQUIRED_FILES:
            path = _safe_manifest_path(
                root,
                manifest_files.get(name),
                sample_id,
                name,
                errors,
            )
            if path is not None:
                paths[name] = path

        metadata_path = paths.get("metadata")
        if metadata_path is None:
            continue

        try:
            metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
            ensure_json_finite(metadata)
        except (json.JSONDecodeError, ValueError) as exc:
            errors.append(
                "METADATA_INVALID {0}: {1}".format(sample_id, exc)
            )
            continue

        if metadata.get("schema_version") != 2:
            errors.append("SCHEMA_VERSION_INVALID: {0}".format(sample_id))

        semantic_fields = (
            "sample_id",
            "split",
            "seed",
            "scene_group_id",
            "sample_kind",
            "pose_mode",
            "negative_kind",
        )
        mismatched = [
            field
            for field in semantic_fields
            if metadata.get(field) != record.get(field)
        ]
        if mismatched:
            errors.append(
                "MANIFEST_METADATA_MISMATCH {0}: {1}".format(
                    sample_id, ",".join(mismatched)
                )
            )

        label_path = paths.get("label")

        if sample_kind == "positive":
            sample_kind_counts["positive"] += 1
            if pose_mode not in POSITIVE_MODES or negative_kind is not None:
                errors.append(
                    "POSITIVE_SEMANTICS_INVALID: {0}".format(sample_id)
                )
            else:
                pose_counts[pose_mode] += 1
                key = _bucket_key(split, "positive", pose_mode)
                bucket_counts[key] = bucket_counts.get(key, 0) + 1

            if label_path is not None:
                lines = [
                    line
                    for line in label_path.read_text(
                        encoding="utf-8"
                    ).splitlines()
                    if line.strip()
                ]
                if not lines:
                    errors.append(
                        "POSITIVE_LABEL_EMPTY: {0}".format(sample_id)
                    )
                elif len(lines) != 1:
                    errors.append(
                        "POSITIVE_LABEL_COUNT_INVALID: {0}".format(sample_id)
                    )
                else:
                    try:
                        class_id, unused_corners = parse_yolo_obb_line(lines[0])
                        if class_id != 0:
                            raise ValueError("class_id must equal zero")
                    except ValueError as exc:
                        errors.append(
                            "POSITIVE_LABEL_INVALID {0}: {1}".format(
                                sample_id, exc
                            )
                        )

        elif sample_kind == "hard_negative":
            sample_kind_counts["hard_negative"] += 1
            if pose_mode is not None or negative_kind not in NEGATIVE_KINDS:
                errors.append(
                    "NEGATIVE_SEMANTICS_INVALID: {0}".format(sample_id)
                )
            else:
                negative_counts[negative_kind] += 1
                key = _bucket_key(split, "hard_negative", negative_kind)
                bucket_counts[key] = bucket_counts.get(key, 0) + 1

            if label_path is not None and label_path.stat().st_size != 0:
                errors.append(
                    "NEGATIVE_LABEL_NOT_EMPTY: {0}".format(sample_id)
                )

            similar_source = metadata.get("similar_object_source")
            if negative_kind == "similar_object":
                if similar_source not in SIMILAR_SOURCES:
                    errors.append(
                        "SIMILAR_SOURCE_INVALID: {0}".format(sample_id)
                    )
                else:
                    similar_source_counts[similar_source] += 1
            elif similar_source is not None:
                errors.append(
                    "SIMILAR_SOURCE_UNEXPECTED: {0}".format(sample_id)
                )
        else:
            errors.append("SAMPLE_KIND_INVALID: {0}".format(sample_id))

    return AuditSummary(
        valid=not errors,
        errors=tuple(errors),
        sample_count=len(records),
        split_counts=split_counts,
        sample_kind_counts=sample_kind_counts,
        pose_counts=pose_counts,
        negative_counts=negative_counts,
        similar_source_counts=similar_source_counts,
        bucket_counts=bucket_counts,
    )


def validate_trial_quota(summary):
    """Raise ValueError unless the exact 800-record trial quota holds."""

    expected_buckets = {}
    for split, buckets in TRIAL_BUCKETS.items():
        for sample_kind, subtype, count in buckets:
            expected_buckets[
                _bucket_key(split, sample_kind, subtype)
            ] = count

    expected = {
        "sample_count": 800,
        "split_counts": {"train": 640, "val": 80, "test": 80},
        "sample_kind_counts": {"positive": 600, "hard_negative": 200},
        "pose_counts": {"upright": 420, "sideways": 150, "inverted": 30},
        "negative_counts": {
            "empty_scene": 80,
            "industrial_clutter": 60,
            "similar_object": 40,
            "extreme_occlusion": 20,
        },
        "similar_source_counts": {
            "geometry": 20,
            "industrial_model": 20,
        },
        "bucket_counts": expected_buckets,
    }

    errors = []
    for name, expected_value in expected.items():
        actual = getattr(summary, name)
        if actual != expected_value:
            errors.append(
                "{0} expected={1!r} actual={2!r}".format(
                    name, expected_value, actual
                )
            )

    if errors:
        raise ValueError("TRIAL_QUOTA_MISMATCH: " + "; ".join(errors))
    return None

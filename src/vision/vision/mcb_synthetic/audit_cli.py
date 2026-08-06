"""Offline integrity and geometry audit for an MCB YOLO-OBB dataset."""

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path

from .dataset_writer import SAMPLE_ID_PATTERN, SPLITS, ensure_json_finite
from .audit import (
    audit_dataset as audit_dataset_v3,
    validate_trial_quota,
)
from .labels import parse_yolo_obb_line
from .projection import polygon_signed_area


@dataclass(frozen=True)
class AuditReport:
    valid: bool
    errors: tuple
    summary: dict


def _statistics(values):
    finite = [float(value) for value in values if value is not None and math.isfinite(float(value))]
    if not finite:
        return {'count': 0, 'min': None, 'max': None, 'mean': None}
    return {
        'count': len(finite), 'min': min(finite), 'max': max(finite),
        'mean': sum(finite) / len(finite),
    }


def _load_manifest(path, errors):
    if not path.is_file():
        errors.append('MANIFEST_MISSING: {0}'.format(path))
        return ()
    records = []
    for line_number, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
        if not line.strip():
            continue
        try:
            record = json.loads(line)
            ensure_json_finite(record)
        except (json.JSONDecodeError, ValueError) as exc:
            errors.append('MANIFEST_INVALID line {0}: {1}'.format(line_number, exc))
            continue
        records.append(record)
    return tuple(records)


def audit_dataset(dataset_root, write_summary=False):
    """Audit all committed samples; never repairs or mutates sample files."""

    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        raise RuntimeError('OpenCV and NumPy are required for dataset audit') from exc
    root = Path(dataset_root).expanduser().resolve()
    errors = []
    records = _load_manifest(root / 'manifests/samples.jsonl', errors)
    if not records:
        errors.append('DATASET_EMPTY')
    sample_ids = [str(record.get('sample_id', '')) for record in records]
    duplicates = sorted({sample_id for sample_id in sample_ids if sample_ids.count(sample_id) > 1})
    for sample_id in duplicates:
        errors.append('DUPLICATE_SAMPLE_ID: {0}'.format(sample_id))
    seeds = [record.get('seed') for record in records]
    if len(seeds) != len(set(seeds)):
        errors.append('DUPLICATE_SEED')
    groups = [record.get('scene_group_id') for record in records]
    if len(groups) != len(set(groups)):
        errors.append('DUPLICATE_SCENE_GROUP_ID')

    split_counts = {split: 0 for split in SPLITS}
    yaws, rolls, pitches, areas, distances, visible_fractions = [], [], [], [], [], []
    positions = []
    for record in records:
        sample_id = str(record.get('sample_id', ''))
        split = str(record.get('split', ''))
        if not SAMPLE_ID_PATTERN.fullmatch(sample_id):
            errors.append('SAMPLE_ID_INVALID: {0}'.format(sample_id))
            continue
        if split not in SPLITS:
            errors.append('SPLIT_INVALID: {0}'.format(sample_id))
            continue
        split_counts[split] += 1
        expected = {
            'image': root / 'images' / split / (sample_id + '.png'),
            'label': root / 'labels' / split / (sample_id + '.txt'),
            'depth': root / 'depth' / split / (sample_id + '.npy'),
            'metadata': root / 'metadata' / split / (sample_id + '.json'),
            'preview': root / 'previews' / (sample_id + '.png'),
        }
        missing = [name for name, path in expected.items() if not path.is_file()]
        if missing:
            errors.append('MISSING_FILE {0}: {1}'.format(sample_id, ','.join(missing)))
            continue
        manifest_files = record.get('files', {})
        for name, path in expected.items():
            if manifest_files.get(name) != str(path.relative_to(root)):
                errors.append('MANIFEST_PATH_MISMATCH {0}: {1}'.format(sample_id, name))
        try:
            label_lines = [line for line in expected['label'].read_text(encoding='utf-8').splitlines() if line.strip()]
            if len(label_lines) != 1:
                raise ValueError('expected exactly one object label')
            class_id, corners = parse_yolo_obb_line(label_lines[0])
            if class_id != 0:
                raise ValueError('class_id must equal zero')
            label_area = abs(polygon_signed_area(corners))
            if label_area <= 1e-8:
                raise ValueError('normalized OBB area is too small')
        except ValueError as exc:
            errors.append('LABEL_INVALID {0}: {1}'.format(sample_id, exc))
            continue
        try:
            metadata = json.loads(expected['metadata'].read_text(encoding='utf-8'))
            ensure_json_finite(metadata)
        except (json.JSONDecodeError, ValueError) as exc:
            errors.append('METADATA_INVALID {0}: {1}'.format(sample_id, exc))
            continue
        if metadata.get('schema_version') != 1 or metadata.get('sample_id') != sample_id or metadata.get('split') != split:
            errors.append('METADATA_IDENTITY_MISMATCH: {0}'.format(sample_id))
            continue
        if metadata.get('seed') != record.get('seed') or metadata.get('scene_group_id') != record.get('scene_group_id'):
            errors.append('MANIFEST_METADATA_MISMATCH: {0}'.format(sample_id))
        metadata_corners = metadata.get('projection', {}).get('obb_corners_normalized', [])
        if (
            len(metadata_corners) != 4
            or any(
                abs(float(corners[index][axis]) - float(metadata_corners[index][axis])) > 1e-6
                for index in range(4) for axis in range(2)
            )
        ):
            errors.append('LABEL_METADATA_MISMATCH: {0}'.format(sample_id))
        rgb = cv2.imread(str(expected['image']), cv2.IMREAD_COLOR)
        try:
            depth = np.load(str(expected['depth']), allow_pickle=False)
        except Exception as exc:
            errors.append('DEPTH_INVALID {0}: {1}'.format(sample_id, exc))
            continue
        if rgb is None:
            errors.append('RGB_INVALID: {0}'.format(sample_id))
            continue
        expected_dtype = metadata.get('depth_dtype')
        if expected_dtype is not None and str(depth.dtype) != str(expected_dtype):
            errors.append(
                'DEPTH_DTYPE_MISMATCH {0}: metadata={1}, actual={2}'.format(
                    sample_id, expected_dtype, depth.dtype,
                )
            )
        image_height = int(metadata.get('image_height', rgb.shape[0]))
        image_width = int(metadata.get('image_width', rgb.shape[1]))
        if rgb.shape[:2] != (image_height, image_width) or depth.shape[:2] != (image_height, image_width):
            errors.append('RGB_DEPTH_SIZE_MISMATCH: {0}'.format(sample_id))
        truth = metadata.get('ground_truth_measurement', {})
        length, width, height = (float(truth.get(name, -1.0)) for name in ('length_m', 'width_m', 'height_m'))
        if not (0.01 <= width <= length <= 0.20 and 0.01 <= height <= 0.20):
            errors.append('TRUTH_SIZE_INVALID: {0}'.format(sample_id))
        pose = metadata.get('entity_pose_world', {})
        position = pose.get('position', [])
        if len(position) == 3:
            positions.append(position)
        rolls.append(pose.get('roll_rad'))
        pitches.append(pose.get('pitch_rad'))
        yaws.append(pose.get('yaw_rad'))
        areas.append(metadata.get('projection', {}).get('projected_area_px'))
        distances.append(truth.get('distance_camera_m'))
        visible_fractions.append(metadata.get('visibility', {}).get('estimated_visible_fraction'))

    committed = set(sample_ids)
    for category, suffix in (('images', '.png'), ('labels', '.txt'), ('depth', '.npy'), ('metadata', '.json')):
        for path in (root / category).glob('*/*' + suffix):
            if path.stem not in committed:
                errors.append('UNMANIFESTED_FILE: {0}'.format(path.relative_to(root)))

    summary = {
        'schema_version': 1,
        'valid': not errors,
        'sample_count': len(records),
        'split_counts': split_counts,
        'error_count': len(errors),
        'errors': list(errors),
        'roll_rad': _statistics(rolls),
        'pitch_rad': _statistics(pitches),
        'yaw_rad': _statistics(yaws),
        'projected_area_px': _statistics(areas),
        'distance_camera_m': _statistics(distances),
        'visible_fraction': _statistics(visible_fractions),
        'position_world_bounds': {
            axis: _statistics(point[index] for point in positions)
            for index, axis in enumerate(('x', 'y', 'z'))
        },
    }
    if write_summary:
        (root / 'dataset_summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, allow_nan=False, indent=2, sort_keys=True) + '\n',
            encoding='utf-8',
        )
    return AuditReport(not errors, tuple(errors), summary)



_legacy_audit_dataset = audit_dataset


def _manifest_looks_v3(dataset_root):
    """Detect V3 from committed metadata, not manifest defaults."""

    root = Path(dataset_root).expanduser().resolve()
    manifest_path = (
        root
        / "manifests"
        / "samples.jsonl"
    )

    if not manifest_path.is_file():
        return False

    for line in manifest_path.read_text(
        encoding="utf-8"
    ).splitlines():
        if not line.strip():
            continue

        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            return False

        relative_metadata = (
            record.get("files", {})
            .get("metadata")
        )
        if not isinstance(
            relative_metadata,
            str,
        ):
            return False

        metadata_path = (
            root / relative_metadata
        ).resolve()

        try:
            metadata_path.relative_to(root)
        except ValueError:
            return False

        if not metadata_path.is_file():
            return False

        try:
            metadata = json.loads(
                metadata_path.read_text(
                    encoding="utf-8"
                )
            )
        except json.JSONDecodeError:
            return False

        return (
            metadata.get("schema_version")
            == 2
        )

    return False

def audit_dataset(dataset_root, write_summary=False):
    if not _manifest_looks_v3(dataset_root):
        return _legacy_audit_dataset(
            dataset_root,
            write_summary=write_summary,
        )

    root = Path(dataset_root).expanduser().resolve()
    summary_object = audit_dataset_v3(root)
    errors = list(summary_object.errors)
    quota_valid = True
    try:
        validate_trial_quota(summary_object)
    except ValueError as exc:
        quota_valid = False
        errors.append(str(exc))

    summary = summary_object.as_dict()
    summary["quota_valid"] = quota_valid
    summary["valid"] = not errors
    summary["error_count"] = len(errors)
    summary["errors"] = list(errors)

    if write_summary:
        (root / "dataset_summary.json").write_text(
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

    return AuditReport(not errors, tuple(errors), summary)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset-root', required=True)
    parsed = parser.parse_args(args)
    report = audit_dataset(parsed.dataset_root, write_summary=True)
    print(json.dumps(report.summary, ensure_ascii=False, indent=2, sort_keys=True))
    raise SystemExit(0 if report.valid else 1)

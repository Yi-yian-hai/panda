#!/usr/bin/env python3
"""Phase 4 dataset audit and finite preview tests."""

import json
from pathlib import Path
import sys
import tempfile
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.audit_cli import audit_dataset  # noqa: E402
from vision.mcb_synthetic.dataset_writer import DatasetWriter, SamplePayload  # noqa: E402
from vision.mcb_synthetic.preview_cli import generate_previews  # noqa: E402


LABEL = '0 0.30 0.30 0.60 0.30 0.60 0.60 0.30 0.60'


def png_bytes():
    success, encoded = cv2.imencode('.png', np.zeros((48, 64, 3), dtype=np.uint8))
    assert success
    return encoded.tobytes()


def npy_bytes():
    from io import BytesIO
    stream = BytesIO()
    np.save(stream, np.ones((48, 64), dtype=np.float32), allow_pickle=False)
    return stream.getvalue()


def metadata(sample_id, split='train', seed=10):
    return {
        'schema_version': 1, 'sample_id': sample_id, 'split': split,
        'seed': seed, 'scene_group_id': 'scene-' + sample_id,
        'image_width': 64, 'image_height': 48,
        'entity_pose_world': {
            'position': [-1.1, -0.8, 0.742], 'roll_rad': 0.1,
            'pitch_rad': -0.1, 'yaw_rad': 0.2,
        },
        'projection': {
            'obb_corners_normalized': [[0.3, 0.3], [0.6, 0.3], [0.6, 0.6], [0.3, 0.6]],
            'obb_corners_px': [[19.2, 14.4], [38.4, 14.4], [38.4, 28.8], [19.2, 28.8]],
            'center_px': [28.8, 21.6], 'angle_rad': 0.0,
            'long_side_px': 19.2, 'short_side_px': 14.4,
            'projected_area_px': 276.48,
        },
        'ground_truth_measurement': {
            'center_world_m': [-1.1, -0.8, 0.783], 'length_m': 0.070,
            'width_m': 0.036, 'height_m': 0.082, 'distance_camera_m': 1.0,
        },
        'visibility': {'estimated_visible_fraction': 1.0},
    }


def write_valid_sample(root, sample_id='mcb_000000', split='train', seed=10):
    writer = DatasetWriter(root)
    writer.write_sample(SamplePayload(
        sample_id, split, seed, 'scene-' + sample_id,
        png_bytes(), npy_bytes(), LABEL, metadata(sample_id, split, seed), png_bytes(),
    ))
    return writer


class TestDatasetAudit(unittest.TestCase):

    def test_valid_paired_dataset_passes_and_writes_summary(self):
        with tempfile.TemporaryDirectory() as directory:
            write_valid_sample(directory)
            report = audit_dataset(directory, write_summary=True)
            self.assertTrue(report.valid, report.errors)
            self.assertEqual(report.summary['sample_count'], 1)
            self.assertTrue((Path(directory) / 'dataset_summary.json').is_file())

    def test_wrong_label_field_count_fails(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = write_valid_sample(directory)
            writer.paths_for('mcb_000000', 'train')['label'].write_text('0 0 0\n')
            report = audit_dataset(directory)
            self.assertFalse(report.valid)
            self.assertTrue(any('LABEL_INVALID' in error for error in report.errors))

    def test_manifest_missing_file_fails(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = write_valid_sample(directory)
            writer.paths_for('mcb_000000', 'train')['depth'].unlink()
            report = audit_dataset(directory)
            self.assertFalse(report.valid)
            self.assertTrue(any('MISSING_FILE' in error for error in report.errors))

    def test_duplicate_manifest_sample_id_fails(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = write_valid_sample(directory)
            line = writer.manifest_path.read_text()
            writer.manifest_path.write_text(line + line)
            report = audit_dataset(directory)
            self.assertFalse(report.valid)
            self.assertTrue(any('DUPLICATE_SAMPLE_ID' in error for error in report.errors))

    def test_preview_generates_only_requested_count(self):
        with tempfile.TemporaryDirectory() as directory, tempfile.TemporaryDirectory() as output:
            write_valid_sample(directory, 'mcb_000000', 'train', 10)
            write_valid_sample(directory, 'mcb_000001', 'val', 11)
            paths = generate_previews(directory, output, count=1)
            self.assertEqual(len(paths), 1)
            self.assertTrue(paths[0].is_file())
            image = cv2.imread(str(paths[0]))
            self.assertEqual(image.shape[:2], (48, 64))

    def test_empty_manifest_is_not_a_valid_training_dataset(self):
        with tempfile.TemporaryDirectory() as directory:
            DatasetWriter(directory)
            report = audit_dataset(directory)
            self.assertFalse(report.valid)
            self.assertTrue(any('DATASET_EMPTY' in error for error in report.errors))

    def test_label_must_match_metadata_projection(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = write_valid_sample(directory)
            writer.paths_for('mcb_000000', 'train')['label'].write_text(
                '0 0.10 0.10 0.20 0.10 0.20 0.20 0.10 0.20\n'
            )
            report = audit_dataset(directory)
            self.assertFalse(report.valid)
            self.assertTrue(any('LABEL_METADATA_MISMATCH' in error for error in report.errors))

    def test_depth_dtype_must_match_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = write_valid_sample(directory)
            with writer.paths_for('mcb_000000', 'train')['metadata'].open() as stream:
                value = json.load(stream)
            value['depth_dtype'] = 'uint16'
            writer.paths_for('mcb_000000', 'train')['metadata'].write_text(json.dumps(value))
            report = audit_dataset(directory)
            self.assertFalse(report.valid)
            self.assertTrue(any('DEPTH_DTYPE_MISMATCH' in error for error in report.errors))


if __name__ == '__main__':
    unittest.main()

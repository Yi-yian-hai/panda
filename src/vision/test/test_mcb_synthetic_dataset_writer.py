#!/usr/bin/env python3
"""Phase 2 tests for atomic single-sample dataset output."""

import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.dataset_writer import DatasetWriter, SamplePayload  # noqa: E402


class TestDatasetWriter(unittest.TestCase):

    def test_writes_rgb_label_depth_metadata_preview_and_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = DatasetWriter(directory)
            payload = SamplePayload(
                sample_id='mcb_000001', split='train', seed=123,
                scene_group_id='scene-1', rgb_png=b'PNG', depth_npy=b'\x93NUMPYdepth',
                label_line='0 0.4 0.3 0.46 0.32 0.44 0.48 0.38 0.46',
                metadata={'schema_version': 1, 'sample_id': 'mcb_000001'},
                preview_png=b'PREVIEW',
            )
            paths = writer.write_sample(payload)
            self.assertTrue(all(path.is_file() for path in paths.values()))
            self.assertEqual(paths['depth'].read_bytes(), b'\x93NUMPYdepth')
            metadata = json.loads(paths['metadata'].read_text(encoding='utf-8'))
            self.assertEqual(metadata['sample_id'], 'mcb_000001')
            manifest = (Path(directory) / 'manifests/samples.jsonl').read_text(encoding='utf-8').splitlines()
            self.assertEqual(len(manifest), 1)
            self.assertEqual(json.loads(manifest[0])['sample_id'], 'mcb_000001')

    def test_nonfinite_metadata_is_rejected_without_partial_sample(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = DatasetWriter(directory)
            payload = SamplePayload(
                'mcb_000001', 'train', 1, 'scene', b'RGB', b'DEPTH',
                '0 0.4 0.3 0.46 0.32 0.44 0.48 0.38 0.46',
                {'schema_version': 1, 'bad': float('nan')}, b'PREVIEW',
            )
            with self.assertRaises(ValueError):
                writer.write_sample(payload)
            self.assertFalse((Path(directory) / 'images/train/mcb_000001.png').exists())

    def test_invalid_sample_id_or_split_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = DatasetWriter(directory)
            with self.assertRaises(ValueError):
                writer.write_sample(SamplePayload('../bad', 'train', 1, 'x', b'a', b'b', 'x', {}, b'c'))
            with self.assertRaises(ValueError):
                writer.write_sample(SamplePayload('mcb_000001', 'other', 1, 'x', b'a', b'b', 'x', {}, b'c'))

    def test_resume_recognizes_committed_sample_without_overwriting(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = DatasetWriter(directory)
            payload = SamplePayload(
                'mcb_000001', 'train', 1, 'scene', b'RGB', b'DEPTH',
                '0 0.4 0.3 0.46 0.32 0.44 0.48 0.38 0.46',
                {'sample_id': 'mcb_000001'}, b'PREVIEW',
            )
            writer.write_sample(payload)
            self.assertTrue(writer.is_committed('mcb_000001'))
            with self.assertRaises(FileExistsError):
                writer.write_sample(payload)
            self.assertEqual(writer.next_available_index(), 2)

    def test_incomplete_sample_is_detected_and_quarantined(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = DatasetWriter(directory)
            incomplete = Path(directory) / 'images/train/mcb_000004.png'
            incomplete.parent.mkdir(parents=True, exist_ok=True)
            incomplete.write_bytes(b'partial')
            found = writer.find_incomplete_samples()
            self.assertIn('mcb_000004', found)
            moved = writer.quarantine_incomplete('mcb_000004')
            self.assertEqual(len(moved), 1)
            self.assertFalse(incomplete.exists())
            self.assertTrue(moved[0].is_file())

    def test_rejection_log_records_reason_without_manifest_commit(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = DatasetWriter(directory)
            writer.record_rejection({
                'sample_id': 'mcb_000003', 'seed': 8, 'attempt': 2,
                'reason': 'OBB_OUTSIDE_IMAGE',
            })
            rejection = json.loads((Path(directory) / 'rejected/rejections.jsonl').read_text().strip())
            self.assertEqual(rejection['reason'], 'OBB_OUTSIDE_IMAGE')
            self.assertFalse(writer.is_committed('mcb_000003'))

    def test_truncated_legacy_manifest_tail_does_not_hide_committed_record(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = DatasetWriter(directory)
            payload = SamplePayload(
                'mcb_000001', 'train', 1, 'scene', b'RGB', b'DEPTH',
                '0 0.4 0.3 0.46 0.32 0.44 0.48 0.38 0.46',
                {'sample_id': 'mcb_000001'}, b'PREVIEW',
            )
            writer.write_sample(payload)
            with writer.manifest_path.open('a') as stream:
                stream.write('{"truncated"')
            self.assertTrue(writer.is_committed('mcb_000001'))


if __name__ == '__main__':
    unittest.main()

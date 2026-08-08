#!/usr/bin/env python3
"""Phase 2 tests for post-scene-change synchronized frame admission."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.capture import SynchronizedFrameGate  # noqa: E402


class TestCapture(unittest.TestCase):

    def test_old_frames_and_first_three_new_pairs_are_discarded(self):
        gate = SynchronizedFrameGate(sync_slop_sec=0.10, discard_after_change=3)
        gate.scene_changed(10.0)
        self.assertFalse(gate.accept(9.9, 9.91))
        self.assertFalse(gate.accept(10.01, 10.02))
        self.assertFalse(gate.accept(10.03, 10.04))
        self.assertFalse(gate.accept(10.05, 10.06))
        self.assertTrue(gate.accept(10.07, 10.08))

    def test_sync_delta_above_slop_is_rejected(self):
        gate = SynchronizedFrameGate(sync_slop_sec=0.10, discard_after_change=0)
        gate.scene_changed(1.0)
        self.assertFalse(gate.accept(1.1, 1.21))
        self.assertEqual(gate.last_rejection_reason, 'SYNC_DELTA_EXCEEDED')

    def test_nonfinite_stamp_is_rejected(self):
        gate = SynchronizedFrameGate()
        gate.scene_changed(0.0)
        self.assertFalse(gate.accept(float('nan'), 1.0))


if __name__ == '__main__':
    unittest.main()

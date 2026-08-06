#!/usr/bin/env python3
from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
RUNNER = (
    ROOT
    / "scripts"
    / "run_mcb_v3_matrix16.sh"
)


class TestMatrix16RunnerSafety(unittest.TestCase):

    def text(self):
        return RUNNER.read_text(
            encoding="utf-8"
        )

    def test_uses_direct_generator_process(self):
        text = self.text()

        self.assertIn(
            "DIRECT_GENERATOR_EXECUTION",
            text,
        )
        self.assertIn(
            "ros2 run",
            text,
        )
        self.assertIn(
            "mcb_synthetic_generate",
            text,
        )
        self.assertNotIn(
            "ros2 launch vision "
            "mcb_synthetic_dataset.launch.py",
            text,
        )

    def test_requires_actual_camera_frames(self):
        text = self.text()

        self.assertIn(
            "CAMERA_FRAME_GATE",
            text,
        )
        self.assertIn(
            "CameraInfo",
            text,
        )
        self.assertIn(
            "/robot3_vision/color/image_raw",
            text,
        )
        self.assertIn(
            "/robot3_vision/depth/image_raw",
            text,
        )

    def test_verifies_every_written_sample(self):
        text = self.text()

        self.assertIn(
            "PER_SAMPLE_VALIDATION",
            text,
        )
        self.assertIn(
            "verify_sample",
            text,
        )
        self.assertIn(
            "MANIFEST_SAMPLE_MISSING",
            text,
        )
        self.assertIn(
            "SAMPLE_FILE_MISSING",
            text,
        )

    def test_finish_marker_is_after_final_checker(self):
        text = self.text()

        checker = text.rfind(
            "check_mcb_v3_matrix16.py"
        )
        finish = text.rfind(
            "matrix16_finished_at.txt"
        )

        self.assertGreaterEqual(checker, 0)
        self.assertGreater(finish, checker)


if __name__ == "__main__":
    unittest.main()

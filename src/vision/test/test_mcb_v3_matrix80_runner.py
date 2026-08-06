#!/usr/bin/env python3
"""Static safety tests for the resumable Matrix80 runner."""

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
RUNNER = (
    ROOT
    / "scripts"
    / "run_mcb_v3_matrix80.sh"
)


class TestMatrix80RunnerSafety(unittest.TestCase):

    def text(self):
        return RUNNER.read_text(encoding="utf-8")

    def test_required_safety_markers_and_outputs_exist(self):
        text = self.text()

        for token in (
            "CAMERA_FRAME_GATE",
            "DIRECT_GENERATOR_EXECUTION",
            "PER_SAMPLE_VALIDATION",
            "BATCH_SIZE=10",
            "matrix80_runtime_events.jsonl",
            "matrix80_failed_sample.json",
            "matrix80_logs",
            "matrix80_finished_at.txt",
        ):
            with self.subTest(token=token):
                self.assertIn(token, text)

    def test_direct_generator_command_is_used(self):
        text = self.text()

        self.assertIn(
            "ros2 run vision mcb_synthetic_generate",
            text,
        )
        self.assertNotIn(
            "ros2 launch vision "
            "mcb_synthetic_dataset.launch.py",
            text,
        )
        self.assertIn(
            '${PIPESTATUS[0]}',
            text,
        )
        self.assertIn(
            'tee -a "$log_file"',
            text,
        )

    def test_exact_generator_parameters_are_present(self):
        text = self.text()

        for token in (
            '--params-file "$PARAM_FILE"',
            '-p "dataset_root:=$ROOT"',
            "-p plan_profile:=trial_800",
            "-p num_samples:=1",
            '-p "start_index:=$index"',
            "-p random_seed:=20260805",
            "-p maximum_sample_retries:=10",
            "-p resume:=false",
            "-p rgb_augmentation_enabled:=true",
            "-p use_sim_time:=true",
        ):
            with self.subTest(token=token):
                self.assertIn(token, text)

    def test_ros_graph_lists_are_materialized_before_grep(self):
        text = self.text()

        self.assertIn(
            'ros2 service list > "$SERVICE_LIST_FILE"',
            text,
        )
        self.assertIn(
            'ros2 topic list > "$TOPIC_LIST_FILE"',
            text,
        )
        self.assertIn(
            'grep -Fxq "$service" "$SERVICE_LIST_FILE"',
            text,
        )
        self.assertIn(
            'grep -Fxq "$topic" "$TOPIC_LIST_FILE"',
            text,
        )

    def test_actual_camera_messages_are_required(self):
        text = self.text()

        for token in (
            "sensor_msgs/msg/CameraInfo",
            "sensor_msgs/msg/Image",
            "/robot3_vision/color/camera_info",
            "/robot3_vision/color/image_raw",
            "/robot3_vision/depth/image_raw",
            "timeout 40s ros2 topic echo",
        ):
            with self.subTest(token=token):
                self.assertIn(token, text)

    def test_resume_stops_on_invalid_committed_sample(self):
        text = self.text()

        self.assertIn("verify_sample", text)
        self.assertIn("record_count", text)
        self.assertIn(
            "INVALID_COMMITTED_SAMPLE",
            text,
        )
        self.assertIn(
            "sample_skipped",
            text,
        )

    def test_final_checker_precedes_finish_marker(self):
        text = self.text()

        checker = text.rfind(
            "check_mcb_v3_matrix80.py"
        )
        finish = text.rfind(
            "matrix80_finished_at.txt"
        )

        self.assertGreaterEqual(checker, 0)
        self.assertGreater(finish, checker)

    def test_reliability_is_written_before_finish_marker(self):
        text = self.text()

        reliability = text.rfind(
            "matrix80_reliability.json"
        )
        finish = text.rfind(
            "matrix80_finished_at.txt"
        )

        self.assertGreaterEqual(reliability, 0)
        self.assertGreater(finish, reliability)


if __name__ == "__main__":
    unittest.main()

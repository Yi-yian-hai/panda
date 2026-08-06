#!/usr/bin/env python3
"""Tests for Matrix80 runtime reliability metrics."""

import json
from pathlib import Path
import sys
import tempfile
import unittest

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from vision.mcb_synthetic.matrix80_reliability import (
    append_runtime_event,
    build_reliability_report,
    load_runtime_events,
    parse_generator_log,
)


PROFILE_PATH = (
    PACKAGE
    / "config"
    / "mcb_synthetic_matrix80.yaml"
)


class TestGeneratorLogParsing(unittest.TestCase):

    def test_multiple_rejections_then_success(self):
        text = """
样本 mcb_000078 第1次尝试拒绝: MEASURED_VISIBILITY_TOO_HIGH
样本 mcb_000078 第2次尝试拒绝: FRAME_TIMEOUT
已生成硬负样本 mcb_000078 (extreme_occlusion): done
"""

        parsed = parse_generator_log(text)

        self.assertEqual(
            parsed["sample_id"],
            "mcb_000078",
        )
        self.assertEqual(
            parsed["attempt_count"],
            3,
        )
        self.assertEqual(
            parsed["rejection_counts"],
            {
                "FRAME_TIMEOUT": 1,
                "MEASURED_VISIBILITY_TOO_HIGH": 1,
            },
        )
        self.assertTrue(parsed["generated"])

    def test_direct_success_is_one_attempt(self):
        parsed = parse_generator_log(
            "已生成正样本 mcb_000004 (upright): done"
        )

        self.assertEqual(parsed["attempt_count"], 1)
        self.assertEqual(parsed["rejection_counts"], {})
        self.assertTrue(parsed["generated"])

    def test_rejections_without_success_are_failed_attempts(self):
        parsed = parse_generator_log(
            "样本 mcb_000078 第1次尝试拒绝: FRAME_TIMEOUT\n"
            "样本 mcb_000078 第2次尝试拒绝: FRAME_TIMEOUT\n"
        )

        self.assertEqual(parsed["attempt_count"], 2)
        self.assertEqual(
            parsed["rejection_counts"],
            {"FRAME_TIMEOUT": 2},
        )
        self.assertFalse(parsed["generated"])

    def test_empty_log_is_zero_attempts(self):
        self.assertEqual(
            parse_generator_log(""),
            {
                "sample_id": None,
                "attempt_count": 0,
                "rejection_counts": {},
                "generated": False,
            },
        )


class TestRuntimeEventStorage(unittest.TestCase):

    def test_append_and_load_jsonl_round_trip(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "runtime_events.jsonl"

            append_runtime_event(
                path,
                {
                    "event_type": "runner_started",
                    "run_id": 1,
                },
            )
            append_runtime_event(
                path,
                {
                    "event_type": "sample_generated",
                    "sample_id": "mcb_000004",
                    "attempt_count": 1,
                    "rejection_counts": {},
                },
            )

            self.assertEqual(
                load_runtime_events(path),
                [
                    {
                        "event_type": "runner_started",
                        "run_id": 1,
                    },
                    {
                        "attempt_count": 1,
                        "event_type": "sample_generated",
                        "rejection_counts": {},
                        "sample_id": "mcb_000004",
                    },
                ],
            )

    def test_missing_event_file_loads_empty(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "missing.jsonl"
            self.assertEqual(
                load_runtime_events(path),
                [],
            )

    def test_invalid_jsonl_has_stable_error(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "events.jsonl"
            path.write_text("{broken\n", encoding="utf-8")

            with self.assertRaisesRegex(
                ValueError,
                "RUNTIME_EVENT_INVALID",
            ):
                load_runtime_events(path)


class TestReliabilityAggregation(unittest.TestCase):

    def setUp(self):
        self.profile = yaml.safe_load(
            PROFILE_PATH.read_text(encoding="utf-8")
        )
        self.upright = next(
            item
            for item in self.profile["samples"]
            if item.get("pose_mode") == "upright"
        )
        self.extreme = next(
            item
            for item in self.profile["samples"]
            if item.get("negative_kind")
            == "extreme_occlusion"
        )

    def test_required_metrics_are_aggregated(self):
        events = [
            {
                "event_type": "runner_started",
                "run_id": 1,
            },
            {
                "event_type": "sample_failed",
                "sample_id": self.extreme["sample_id"],
                "attempt_count": 2,
                "rejection_counts": {
                    "FRAME_TIMEOUT": 1,
                    "MEASURED_VISIBILITY_TOO_HIGH": 1,
                },
            },
            {
                "event_type": "generator_exit",
                "sample_id": self.extreme["sample_id"],
                "exit_code": 4,
            },
            {
                "event_type": "runner_started",
                "run_id": 2,
            },
            {
                "event_type": "sample_generated",
                "sample_id": self.extreme["sample_id"],
                "attempt_count": 1,
                "rejection_counts": {},
            },
            {
                "event_type": "sample_generated",
                "sample_id": self.upright["sample_id"],
                "attempt_count": 2,
                "rejection_counts": {
                    "FRAME_TIMEOUT": 1,
                },
            },
            {
                "event_type": "sample_skipped",
                "sample_id": self.profile["samples"][1]["sample_id"],
            },
            {
                "event_type": "camera_gate_failure",
            },
            {
                "event_type": "gazebo_service_failure",
            },
        ]

        report = build_reliability_report(
            self.profile,
            events,
            "2026-08-06T20:00:00+08:00",
            "2026-08-06T20:10:00+08:00",
        )

        self.assertEqual(report["generated_count"], 2)
        self.assertEqual(report["skipped_count"], 1)
        self.assertEqual(report["failed_count"], 1)
        self.assertEqual(report["runner_restart_count"], 1)
        self.assertEqual(report["total_rejections"], 3)
        self.assertEqual(
            report["rejection_counts"],
            {
                "FRAME_TIMEOUT": 2,
                "MEASURED_VISIBILITY_TOO_HIGH": 1,
            },
        )
        self.assertEqual(report["maximum_attempt_count"], 3)
        self.assertEqual(report["mean_attempt_count"], 2.5)
        self.assertEqual(
            report["attempts_by_sample"][
                self.extreme["sample_id"]
            ],
            3,
        )
        self.assertEqual(
            report["extreme_occlusion_attempts"][
                "total_attempts"
            ],
            3,
        )
        self.assertEqual(report["camera_gate_failures"], 1)
        self.assertEqual(report["gazebo_service_failures"], 1)
        self.assertEqual(report["generator_nonzero_exits"], 1)
        self.assertEqual(report["total_duration_seconds"], 600.0)
        self.assertFalse(report["manual_sample_surgery"])

    def test_historical_failure_remains_after_final_success(self):
        sample_id = self.extreme["sample_id"]
        report = build_reliability_report(
            self.profile,
            [
                {
                    "event_type": "sample_failed",
                    "sample_id": sample_id,
                    "attempt_count": 2,
                    "rejection_counts": {
                        "FRAME_TIMEOUT": 2,
                    },
                },
                {
                    "event_type": "sample_generated",
                    "sample_id": sample_id,
                    "attempt_count": 1,
                    "rejection_counts": {},
                },
            ],
            None,
            None,
        )

        self.assertEqual(report["generated_count"], 1)
        self.assertEqual(report["failed_count"], 1)
        self.assertEqual(
            report["attempts_by_sample"][sample_id],
            3,
        )

    def test_manual_surgery_defaults_false_and_can_be_detected(self):
        clean = build_reliability_report(
            self.profile,
            [],
            None,
            None,
        )
        self.assertFalse(clean["manual_sample_surgery"])

        dirty = build_reliability_report(
            self.profile,
            [
                {
                    "event_type": "manual_sample_surgery",
                }
            ],
            None,
            None,
        )
        self.assertTrue(dirty["manual_sample_surgery"])


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Regression tests for synthetic generator capture and shutdown resilience."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1]),
)

from vision.mcb_synthetic.capture import (  # noqa: E402
    RosSynchronizedCapture,
)

import vision.mcb_synthetic.generator_node as generator_node  # noqa: E402


class EventAlreadySet:
    """Represent an event that wakes the waiter immediately."""

    def wait(self, timeout_sec):
        del timeout_sec
        return True


class TestCaptureWaitContract(unittest.TestCase):

    def test_event_without_frame_raises_timeout_instead_of_returning_none(self):
        capture = RosSynchronizedCapture.__new__(
            RosSynchronizedCapture
        )

        capture._event = EventAlreadySet()
        capture._latest = None
        capture.gate = SimpleNamespace(
            last_rejection_reason='NO_ACCEPTED_RGB_DEPTH_PAIR'
        )

        with self.assertRaises(TimeoutError) as context:
            capture.wait(0.1)

        self.assertIn(
            'RGB_DEPTH_EMPTY_AFTER_EVENT',
            str(context.exception),
        )


class FakeRclpy:
    def __init__(self, context_ok):
        self.context_ok = bool(context_ok)
        self.shutdown_calls = 0

    def ok(self):
        return self.context_ok

    def shutdown(self):
        self.shutdown_calls += 1


class TestSafeShutdownContract(unittest.TestCase):

    def test_shutdown_is_skipped_when_rclpy_context_is_already_closed(self):
        helper = getattr(
            generator_node,
            'shutdown_rclpy_if_ok',
            None,
        )

        self.assertTrue(
            callable(helper),
            'generator_node must provide shutdown_rclpy_if_ok',
        )

        fake = FakeRclpy(context_ok=False)

        helper(fake)

        self.assertEqual(fake.shutdown_calls, 0)

    def test_shutdown_is_called_once_when_context_is_open(self):
        helper = getattr(
            generator_node,
            'shutdown_rclpy_if_ok',
            None,
        )

        self.assertTrue(
            callable(helper),
            'generator_node must provide shutdown_rclpy_if_ok',
        )

        fake = FakeRclpy(context_ok=True)

        helper(fake)

        self.assertEqual(fake.shutdown_calls, 1)


if __name__ == '__main__':
    unittest.main()

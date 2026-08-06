#!/usr/bin/env python3
from pathlib import Path
import sys
import unittest

VISION_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VISION_ROOT))

from vision.mcb_synthetic import generator_node


WAIT_FOR_TRANSFORM = getattr(
    generator_node,
    "wait_for_transform",
    None,
)


class RetryableTransformError(Exception):
    pass


class FakeClock:
    def __init__(self):
        self.now = 0.0
        self.sleeps = []

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.now += seconds


class TestTransformWait(unittest.TestCase):

    def require_helper(self):
        self.assertIsNotNone(
            WAIT_FOR_TRANSFORM,
            "wait_for_transform is missing",
        )
        return WAIT_FOR_TRANSFORM

    def test_retries_until_transform_becomes_available(self):
        helper = self.require_helper()
        clock = FakeClock()
        attempts = []

        def lookup():
            attempts.append(clock.now)
            if len(attempts) < 3:
                raise RetryableTransformError("not ready")
            return "transform"

        result = helper(
            lookup,
            timeout_sec=1.0,
            retryable_exceptions=(RetryableTransformError,),
            pause_sec=0.1,
            monotonic_fn=clock.monotonic,
            sleep_fn=clock.sleep,
        )

        self.assertEqual(result, "transform")
        self.assertEqual(len(attempts), 3)
        self.assertEqual(clock.sleeps, [0.1, 0.1])

    def test_timeout_reraises_last_transform_error(self):
        helper = self.require_helper()
        clock = FakeClock()

        def lookup():
            raise RetryableTransformError("still missing")

        with self.assertRaisesRegex(
            RetryableTransformError,
            "still missing",
        ):
            helper(
                lookup,
                timeout_sec=0.25,
                retryable_exceptions=(RetryableTransformError,),
                pause_sec=0.1,
                monotonic_fn=clock.monotonic,
                sleep_fn=clock.sleep,
            )

        self.assertGreaterEqual(clock.now, 0.25)

    def test_non_retryable_error_is_not_hidden(self):
        helper = self.require_helper()
        clock = FakeClock()

        def lookup():
            raise ValueError("programming error")

        with self.assertRaisesRegex(ValueError, "programming error"):
            helper(
                lookup,
                timeout_sec=1.0,
                retryable_exceptions=(RetryableTransformError,),
                pause_sec=0.1,
                monotonic_fn=clock.monotonic,
                sleep_fn=clock.sleep,
            )

        self.assertEqual(clock.sleeps, [])

    def test_generator_lookup_is_wired_to_wait_helper(self):
        source = (
            VISION_ROOT
            / "vision"
            / "mcb_synthetic"
            / "generator_node.py"
        ).read_text(encoding="utf-8")

        self.assertIn("return wait_for_transform(", source)
        self.assertIn(
            "self._number('service_wait_timeout_sec')",
            source,
        )


if __name__ == "__main__":
    unittest.main()

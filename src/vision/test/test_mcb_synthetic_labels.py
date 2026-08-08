#!/usr/bin/env python3
"""Phase 1 tests for YOLO-OBB serialization and canonical metrics."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.labels import (  # noqa: E402
    angle_error_pi_equivalent,
    parse_yolo_obb_line,
    serialize_yolo_obb,
    standardize_long_short,
    validate_obb_corners,
)


class TestLabels(unittest.TestCase):

    def setUp(self):
        self.corners = ((0.4, 0.3), (0.46, 0.32), (0.44, 0.48), (0.38, 0.46))

    def test_yolo_obb_has_nine_fields_and_round_trips(self):
        line = serialize_yolo_obb(0, self.corners)
        self.assertEqual(len(line.split()), 9)
        class_id, corners = parse_yolo_obb_line(line)
        self.assertEqual(class_id, 0)
        for actual, expected in zip(corners, self.corners):
            for a, b in zip(actual, expected):
                self.assertAlmostEqual(a, b, places=6)

    def test_values_must_be_normalized_and_finite(self):
        with self.assertRaises(ValueError):
            serialize_yolo_obb(0, tuple((x * 3.0, y * 3.0) for x, y in self.corners))
        invalid = list(self.corners)
        invalid[0] = (math.inf, invalid[0][1])
        with self.assertRaises(ValueError):
            serialize_yolo_obb(0, invalid)

    def test_degenerate_and_self_intersecting_quads_are_rejected(self):
        with self.assertRaises(ValueError):
            validate_obb_corners([[0, 0], [1, 0], [2, 0], [3, 0]])
        with self.assertRaises(ValueError):
            validate_obb_corners([[0, 0], [1, 1], [0, 1], [1, 0]])

    def test_long_short_and_angle_are_standardized(self):
        long_side, short_side, angle = standardize_long_short(10.0, 20.0, 0.0)
        self.assertEqual((long_side, short_side), (20.0, 10.0))
        self.assertAlmostEqual(abs(angle), math.pi / 2.0)

    def test_angle_error_uses_pi_equivalence(self):
        self.assertAlmostEqual(angle_error_pi_equivalent(0.01, math.pi - 0.01), 0.02)

    def test_wrong_field_count_or_class_is_rejected(self):
        with self.assertRaises(ValueError):
            parse_yolo_obb_line('0 0 0 1 1')
        with self.assertRaises(ValueError):
            serialize_yolo_obb(-1, self.corners)


if __name__ == '__main__':
    unittest.main()

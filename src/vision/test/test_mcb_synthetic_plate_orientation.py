#!/usr/bin/env python3
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1]),
)


class TestCameraFacingPlateOrientation(
    unittest.TestCase
):

    def helper(self):
        from vision.mcb_synthetic import generator_node

        self.assertTrue(
            hasattr(
                generator_node,
                "camera_facing_plate_rpy",
            ),
            "camera_facing_plate_rpy must exist",
        )

        return generator_node.camera_facing_plate_rpy

    @staticmethod
    def rotate_local_y(roll, pitch, yaw):
        cr = math.cos(roll)
        sr = math.sin(roll)
        cp = math.cos(pitch)
        sp = math.sin(pitch)
        cy = math.cos(yaw)
        sy = math.sin(yaw)

        # 第二列：Rz(yaw) * Ry(pitch) * Rx(roll)
        return (
            cy * sp * sr - sy * cr,
            sy * sp * sr + cy * cr,
            cp * sr,
        )

    def assert_faces_view(self, view):
        helper = self.helper()

        roll, pitch, yaw = helper(view)

        actual = self.rotate_local_y(
            roll,
            pitch,
            yaw,
        )

        norm = math.sqrt(
            sum(value * value for value in view)
        )

        expected = tuple(
            value / norm
            for value in view
        )

        for actual_value, expected_value in zip(
            actual,
            expected,
        ):
            self.assertAlmostEqual(
                actual_value,
                expected_value,
                places=12,
            )

    def test_overhead_camera_view(self):
        # 当前生产线相机主要位于目标上方。
        self.assert_faces_view(
            (0.0, 0.21, 0.98)
        )

    def test_oblique_camera_view(self):
        self.assert_faces_view(
            (0.30, -0.40, 0.8660254)
        )

    def test_opposite_oblique_view(self):
        self.assert_faces_view(
            (-0.25, 0.35, 0.90)
        )

    def test_zero_view_vector_is_rejected(self):
        helper = self.helper()

        with self.assertRaisesRegex(
            ValueError,
            "view_unit",
        ):
            helper((0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()

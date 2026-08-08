#!/usr/bin/env python3
"""Phase 1 tests for SDF geometry and plane-safe placement."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_synthetic.model_geometry import load_box_geometry  # noqa: E402
from vision.mcb_synthetic.sampling import (  # noqa: E402
    lowest_corner_z,
    plane_safe_origin_z,
)
from vision.mcb_synthetic.types import ScenePose  # noqa: E402


MODEL = (
    Path(__file__).resolve().parents[2]
    / 'conveyor_belt_sim/models/dg_mcb_2p/model.sdf'
)


def allclose(actual, expected, tolerance=1e-9):
    return all(abs(float(a) - float(b)) <= tolerance for a, b in zip(actual, expected))


class TestModelGeometry(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.geometry = load_box_geometry(MODEL, collision_name='main_collision')

    def test_sdf_size_center_and_axes(self):
        self.assertTrue(allclose(self.geometry.size_m, [0.036, 0.070, 0.082]))
        self.assertTrue(allclose(self.geometry.local_bbox_center_m, [0.0, 0.0, 0.041]))
        self.assertTrue(allclose(self.geometry.long_axis_local, [0.0, 1.0, 0.0]))
        self.assertTrue(allclose(self.geometry.short_axis_local, [1.0, 0.0, 0.0]))
        self.assertAlmostEqual(self.geometry.model_origin_to_bottom_m, 0.0)

    def test_eight_corners_cover_exact_bounds(self):
        corners = self.geometry.local_corners_8
        self.assertEqual((len(corners), len(corners[0])), (8, 3))
        self.assertEqual(len({tuple(row) for row in corners}), 8)
        self.assertTrue(allclose([min(row[i] for row in corners) for i in range(3)], [-0.018, -0.035, 0.0]))
        self.assertTrue(allclose([max(row[i] for row in corners) for i in range(3)], [0.018, 0.035, 0.082]))

    def test_rotated_lowest_z_and_plane_placement(self):
        pose = ScenePose.from_rpy([0.0, 0.0, 0.0], math.radians(12), math.radians(-9), 0.4)
        relative_min = lowest_corner_z(self.geometry.local_corners_8, pose.quaternion_world)
        origin_z = plane_safe_origin_z(
            self.geometry.local_corners_8,
            pose.quaternion_world,
            working_plane_z=0.741,
            plane_clearance_m=0.001,
        )
        self.assertAlmostEqual(origin_z + relative_min, 0.742, places=12)

    def test_nonfinite_sdf_geometry_is_rejected(self):
        with self.assertRaises(ValueError):
            load_box_geometry(MODEL, collision_name='does_not_exist')


if __name__ == '__main__':
    unittest.main()

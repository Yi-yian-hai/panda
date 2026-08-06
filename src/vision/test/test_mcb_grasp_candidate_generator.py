#!/usr/bin/env python3
"""Top-down and angled geometric grasp candidate contracts."""

import math
from pathlib import Path
import sys
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_grasp_candidate_generator import (  # noqa: E402
    CandidateConfig,
    generate_grasp_candidates,
    select_recommended_candidate,
)
from vision.mcb_depth_geometry import quaternion_to_rotation_matrix  # noqa: E402


def generate(tilts=(20.0, 35.0), maximum=45.0, long_feasible=True):
    config = CandidateConfig(
        closing_axis='y',
        gripper_axis_offset_rad=0.0,
        grasp_center_offset_m=0.0,
        approach_clearance_m=0.080,
        pregrasp_distance_m=0.120,
        retreat_distance_m=0.100,
        angled_grasp_enabled=True,
        angled_grasp_tilts_deg=tilts,
        maximum_tilt_deg=maximum,
        working_plane_z=0.741,
    )
    return generate_grasp_candidates(
        center_world=(-1.1, -0.83, 0.782),
        long_axis_world=(1.0, 0.0, 0.0),
        short_axis_world=(0.0, 1.0, 0.0),
        surface_normal_world=(0.0, 0.0, 1.0),
        length_m=0.070,
        width_m=0.036,
        height_m=0.082,
        short_feasible=True,
        short_required_width_m=0.046,
        long_feasible=long_feasible,
        long_required_width_m=0.080,
        detection_confidence=0.9,
        measurement_score=0.9,
        occlusion_score=1.0,
        short_clearance_score=0.9,
        long_clearance_score=0.8,
        config=config,
    )


class TestCandidateGenerator(unittest.TestCase):

    def test_invalid_candidate_axis_is_rejected_at_configuration(self):
        with self.assertRaises(ValueError):
            CandidateConfig('z', 0.0, 0.0, 0.08, 0.12, 0.10, True, (20.0,), 45.0, 0.741)

    def test_short_side_top_down_exists_and_is_preferred_on_tie(self):
        candidates = generate(tilts=())
        names = [candidate.grasp_type for candidate in candidates]
        self.assertIn('top_down_short_side', names)
        recommended = select_recommended_candidate(candidates)
        self.assertEqual(recommended.grasp_type, 'top_down_short_side')

    def test_long_side_candidates_exist_when_feasible(self):
        names = [candidate.grasp_type for candidate in generate(tilts=())]
        self.assertIn('top_down_long_side', names)

    def test_long_side_candidates_are_absent_when_infeasible(self):
        names = [candidate.grasp_type for candidate in generate(tilts=(), long_feasible=False)]
        self.assertNotIn('top_down_long_side', names)

    def test_20_and_35_degree_signed_candidates_are_generated(self):
        candidates = generate()
        short_angled = [candidate for candidate in candidates if candidate.grasp_type.startswith('angled_short')]
        tilts = sorted(round(math.degrees(candidate.tilt_rad)) for candidate in short_angled)
        self.assertEqual(tilts, [-35, -20, 20, 35])
        self.assertTrue(all(candidate.approach_vector[2] < 0.0 for candidate in short_angled))

    def test_angled_pose_keeps_physical_closing_axis_on_contact_axis(self):
        candidate = next(
            item for item in generate()
            if item.grasp_type == 'angled_short_side_positive_20deg'
        )
        rotation = quaternion_to_rotation_matrix(
            candidate.grasp_pose.orientation
        )
        # Tests use CandidateConfig.closing_axis='y'.
        closing_world = tuple(rotation[row][1] for row in range(3))
        for actual, expected in zip(
            closing_world, candidate.contact_axis_world
        ):
            self.assertAlmostEqual(actual, expected, delta=1e-9)

    def test_tilt_above_maximum_is_rejected(self):
        candidates = generate(tilts=(20.0, 50.0), maximum=45.0)
        self.assertFalse(any(abs(round(math.degrees(c.tilt_rad))) == 50 for c in candidates))

    def test_contact_points_lie_on_opposite_short_sides(self):
        candidate = next(c for c in generate(tilts=()) if c.grasp_type == 'top_down_short_side')
        self.assertAlmostEqual(candidate.contact_point_left[1], -0.83 + 0.018)
        self.assertAlmostEqual(candidate.contact_point_right[1], -0.83 - 0.018)
        self.assertAlmostEqual(candidate.recommended_width_m, 0.046)

    def test_top_down_pregrasp_and_grasp_stay_above_plane(self):
        candidate = next(c for c in generate(tilts=()) if c.grasp_type == 'top_down_short_side')
        self.assertGreater(candidate.grasp_pose.position[2], 0.741)
        self.assertGreater(candidate.pregrasp_pose.position[2], candidate.grasp_pose.position[2])

    def test_quaternions_are_finite_and_normalized(self):
        for candidate in generate():
            norm = math.sqrt(sum(value * value for value in candidate.grasp_pose.orientation))
            self.assertAlmostEqual(norm, 1.0, delta=1e-9)
            self.assertTrue(all(math.isfinite(value) for value in candidate.grasp_pose.orientation))

    def test_axis_offset_is_calibration_while_contacts_stay_on_object_axis(self):
        config = CandidateConfig(
            'y', 0.2, 0.0, 0.08, 0.12, 0.10, False, (), 45.0, 0.741
        )
        candidate = generate_grasp_candidates(
            center_world=(0.0, 0.0, 0.782),
            long_axis_world=(1.0, 0.0, 0.0),
            short_axis_world=(0.0, 1.0, 0.0),
            surface_normal_world=(0.0, 0.0, 1.0),
            length_m=0.070, width_m=0.036, height_m=0.082,
            short_feasible=True, short_required_width_m=0.046,
            long_feasible=False, long_required_width_m=0.0,
            detection_confidence=0.9, measurement_score=0.9,
            occlusion_score=1.0, short_clearance_score=1.0,
            long_clearance_score=0.0, config=config,
        )[0]
        rotation = quaternion_to_rotation_matrix(candidate.grasp_pose.orientation)
        command_y = tuple(rotation[row][1] for row in range(3))
        calibrated_physical_y = (
            math.cos(-0.2) * command_y[0] - math.sin(-0.2) * command_y[1],
            math.sin(-0.2) * command_y[0] + math.cos(-0.2) * command_y[1],
            0.0,
        )
        self.assertAlmostEqual(calibrated_physical_y[0], 0.0, delta=1e-9)
        self.assertAlmostEqual(calibrated_physical_y[1], 1.0, delta=1e-9)
        self.assertEqual(candidate.contact_axis_world, (0.0, 1.0, 0.0))

    def test_nonzero_axis_offset_fails_closed_for_angled_candidate(self):
        config = CandidateConfig(
            'y', 0.2, 0.0, 0.08, 0.12, 0.10,
            True, (20.0,), 45.0, 0.741,
        )
        candidates = generate_grasp_candidates(
            center_world=(0.0, 0.0, 0.782),
            long_axis_world=(1.0, 0.0, 0.0),
            short_axis_world=(0.0, 1.0, 0.0),
            surface_normal_world=(0.0, 0.0, 1.0),
            length_m=0.070, width_m=0.036, height_m=0.082,
            short_feasible=True, short_required_width_m=0.046,
            long_feasible=False, long_required_width_m=0.0,
            detection_confidence=0.9, measurement_score=0.9,
            occlusion_score=1.0, short_clearance_score=0.9,
            long_clearance_score=0.0, config=config,
        )
        angled = [candidate for candidate in candidates if candidate.tilt_rad]
        self.assertTrue(angled)
        self.assertTrue(all(not candidate.feasible for candidate in angled))
        self.assertTrue(all(
            candidate.reason == 'ANGLED_AXIS_OFFSET_UNCALIBRATED'
            for candidate in angled
        ))

    def test_clearance_and_retreat_distances_generate_explicit_poses(self):
        candidate = next(
            c for c in generate(tilts=())
            if c.grasp_type == 'top_down_short_side'
        )
        self.assertAlmostEqual(
            candidate.approach_clearance_pose.position[2]
            - candidate.grasp_pose.position[2],
            0.080,
        )
        self.assertAlmostEqual(
            candidate.retreat_pose.position[2]
            - candidate.grasp_pose.position[2],
            0.100,
        )

    def test_approach_clearance_is_distinct_from_opening_margin(self):
        config = CandidateConfig(
            'y', 0.0, 0.0, 0.08, 0.12, 0.10,
            False, (), 45.0, 0.741,
            minimum_clearance_score=0.20,
        )
        candidate = generate_grasp_candidates(
            center_world=(0.0, 0.0, 0.782),
            long_axis_world=(1.0, 0.0, 0.0),
            short_axis_world=(0.0, 1.0, 0.0),
            surface_normal_world=(0.0, 0.0, 1.0),
            length_m=0.070, width_m=0.036, height_m=0.082,
            short_feasible=True, short_required_width_m=0.046,
            long_feasible=False, long_required_width_m=0.0,
            detection_confidence=0.9, measurement_score=0.9,
            occlusion_score=1.0, short_clearance_score=0.9,
            long_clearance_score=0.0, config=config,
            clearance_overrides={'top_down_short_side': 0.0},
        )[0]
        self.assertEqual(candidate.opening_margin_score, 0.9)
        self.assertEqual(candidate.clearance_score, 0.0)
        self.assertFalse(candidate.feasible)
        self.assertEqual(candidate.reason, 'APPROACH_BLOCKED')


if __name__ == '__main__':
    unittest.main()

#!/usr/bin/env python3
"""Robot-neutral bridge policies, independent of a running ROS graph."""

from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision.mcb_task_bridge import (  # noqa: E402
    CandidateSnapshot,
    ObservationSnapshot,
    build_invalid_detection_records,
    build_bridge_records,
)


def observation(**changes):
    values = {
        'stamp_sec': 10.0,
        'frame_id': 'world',
        'detected': True,
        'orientation_valid': True,
        'measurement_valid': True,
        'confidence': 0.8,
        'pose': ((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
        'size_m': (0.070, 0.036, 0.082),
        'long_axis': (2.0, 0.0, 0.0),
        'short_axis': (0.0, 3.0, 0.0),
        'surface_normal': (0.0, 0.0, 4.0),
        'distance_m': 1.0,
        'measurement_quality': 0.9,
        'status_reasons': (),
    }
    values.update(changes)
    return ObservationSnapshot(**values)


def candidate():
    pose = ((1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0))
    return CandidateSnapshot(
        candidate_id='candidate_0', grasp_type='top_down_short_side',
        pregrasp_pose=pose, grasp_pose=pose, retreat_pose=pose,
        approach_vector=(0.0, 0.0, -2.0), closing_axis=(0.0, 3.0, 0.0),
        contact_points=((0.98, 2.0, 3.0), (1.02, 2.0, 3.0)),
        required_opening_m=0.046, score=0.8, geometric_feasible=True,
        feasibility_reason='OK', constraints=('GEOMETRY_ONLY',),
    )


class TestTaskBridge(unittest.TestCase):

    def test_stamp_and_frame_are_inherited(self):
        output = build_bridge_records(observation(), (candidate(),), 10.1, 0.5, 'world')
        self.assertEqual(output.observation['stamp_sec'], 10.0)
        self.assertEqual(output.observation['frame_id'], 'world')
        self.assertEqual(output.candidates[0]['frame_id'], 'world')

    def test_orientation_and_measurement_are_independent(self):
        output = build_bridge_records(
            observation(orientation_valid=True, measurement_valid=False),
            (candidate(),), 10.1, 0.5, 'world',
        )
        self.assertTrue(output.observation['orientation_valid'])
        self.assertFalse(output.observation['measurement_valid'])
        self.assertEqual(output.candidates, ())

    def test_axes_are_unitized(self):
        output = build_bridge_records(observation(), (), 10.1, 0.5, 'world')
        for key in ('long_axis', 'short_axis', 'surface_normal'):
            vector = output.observation[key]
            self.assertAlmostEqual(math.sqrt(sum(value * value for value in vector)), 1.0)

    def test_stale_observation_safely_clears_measurement_and_candidates(self):
        output = build_bridge_records(observation(), (candidate(),), 11.0, 0.5, 'world')
        self.assertFalse(output.observation['measurement_valid'])
        self.assertIn('STALE_OBSERVATION', output.observation['status_reasons'])
        self.assertEqual(output.candidates, ())

    def test_tf_failure_safely_clears_measurement_and_candidates(self):
        output = build_bridge_records(
            observation(frame_id='camera'), (candidate(),), 10.1, 0.5,
            'world', transform_available=False,
        )
        self.assertFalse(output.observation['measurement_valid'])
        self.assertIn('TF_UNAVAILABLE', output.observation['status_reasons'])
        self.assertEqual(output.candidates, ())

    def test_no_detection_does_not_claim_tf_failure(self):
        output = build_invalid_detection_records(10.0, 'world', 'NO_DETECTION')
        self.assertEqual(output.observation['frame_id'], 'world')
        self.assertEqual(output.observation['status_reasons'], ('NO_DETECTION',))
        self.assertEqual(output.candidates, ())

    def test_geometry_never_implies_ik_or_collision_checks(self):
        output = build_bridge_records(observation(), (candidate(),), 10.1, 0.5, 'world')
        item = output.candidates[0]
        self.assertTrue(item['geometric_feasible'])
        self.assertFalse(item['ik_checked'])
        self.assertFalse(item['collision_checked'])
        self.assertLess(item['required_opening_m'], 1.0)

    def test_node_source_has_no_control_client(self):
        source = (Path(__file__).resolve().parents[1] / 'vision' / 'mcb_task_bridge_node.py').read_text(encoding='utf-8')
        forbidden = ('MoveGroupInterface', 'ActionClient', 'FollowJointTrajectory', 'GripperCommand', 'NavigateToPose')
        for token in forbidden:
            self.assertNotIn(token, source)

    def test_node_does_not_shadow_rclpy_subscription_storage(self):
        source = (Path(__file__).resolve().parents[1] / 'vision' / 'mcb_task_bridge_node.py').read_text(encoding='utf-8')
        self.assertNotIn('def _subscriptions(', source)
        self.assertIn('def _create_subscriptions(', source)

    def test_v2_publishes_stamped_axes_for_frame_consistency(self):
        source = (Path(__file__).resolve().parents[1] / 'vision' / 'mcb_3d_grasp_node.py').read_text(encoding='utf-8')
        for topic in ('/vision/mcb/long_axis_3d', '/vision/mcb/short_axis_3d', '/vision/mcb/surface_normal_3d'):
            self.assertIn(topic, source)


if __name__ == '__main__':
    unittest.main()

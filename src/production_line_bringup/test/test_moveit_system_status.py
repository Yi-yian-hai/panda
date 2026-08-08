#!/usr/bin/env python3
"""Read-only MoveIt status must expose exactly three non-executing systems."""

from pathlib import Path
import sys
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from production_line_bringup.moveit_system_status import (  # noqa: E402
    derive_all_system_statuses,
)


class TestMoveItSystemStatus(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.profile = yaml.safe_load(
            (ROOT / 'config' / 'moveit_system_profiles.yaml').read_text(encoding='utf-8')
        )

    def test_exactly_three_system_statuses_and_no_split_robot2_robot3(self):
        statuses = derive_all_system_statuses(self.profile, (), {})
        self.assertEqual([item['system_id'] for item in statuses], [
            'robot1_moveit', 'robot2_robot3_joint_moveit', 'mobile_arm_moveit'
        ])
        self.assertNotIn('robot2_moveit', str(statuses))
        self.assertNotIn('robot3_moveit', str(statuses))

    def test_online_profiles_have_no_legacy_root_conflict_reason(self):
        from pathlib import Path

        profile_path = (
            Path(__file__).resolve().parents[1]
            / 'config'
            / 'moveit_system_profiles.yaml'
        )
        profile_text = profile_path.read_text(encoding='utf-8')

        self.assertNotIn(
            'LEGACY_ROOT_MOVE_GROUP_NAMESPACE_CONFLICT',
            profile_text,
        )

    def test_namespaced_node_and_parameters_are_reported_read_only(self):
        node = '/robot2_robot3_moveit/move_group'
        statuses = derive_all_system_statuses(
            self.profile,
            (node,),
            {node: {
                'robot_description', 'robot_description_semantic',
                'publish_planning_scene',
            }},
        )
        joint = {item['system_id']: item for item in statuses}[
            'robot2_robot3_joint_moveit'
        ]
        self.assertTrue(joint['move_group_available'])
        self.assertTrue(joint['robot_description_available'])
        self.assertTrue(joint['semantic_description_available'])
        self.assertTrue(joint['planning_scene_available'])
        self.assertEqual(joint['available_planning_groups'], [
            'left_ur_manipulator', 'right_ur_manipulator', 'dual_arm'
        ])

    def test_disabled_mobile_profile_is_explicitly_unavailable(self):
        mobile = derive_all_system_statuses(self.profile, (), {})[-1]
        self.assertEqual(mobile['system_id'], 'mobile_arm_moveit')
        self.assertFalse(mobile['move_group_available'])
        self.assertFalse(mobile['execution_enabled'])
        self.assertIn('DISABLED_PROFILE', mobile['status_reasons'])

    def test_execution_is_false_even_if_move_group_exists(self):
        nodes = tuple(
            system['move_group_node']
            for system in self.profile['moveit_systems'].values()
        )
        statuses = derive_all_system_statuses(self.profile, nodes, {})
        self.assertTrue(all(item['execution_enabled'] is False for item in statuses))

    def test_status_node_source_has_no_planning_or_control_client(self):
        source = (
            ROOT / 'production_line_bringup' / 'moveit_system_status_node.py'
        ).read_text(encoding='utf-8')
        for token in (
            'ActionClient', 'MoveGroupInterface', 'FollowJointTrajectory',
            'GripperCommand', 'NavigateToPose', 'switch_controller',
        ):
            self.assertNotIn(token, source)

    def test_status_node_uses_humble_list_parameters_service(self):
        source = (
            ROOT / 'production_line_bringup' / 'moveit_system_status_node.py'
        ).read_text(encoding='utf-8')
        self.assertIn('from rcl_interfaces.srv import ListParameters', source)
        self.assertNotIn('rclpy.parameter_client', source)

    def test_directly_installed_status_script_invokes_main(self):
        source = (
            ROOT / 'production_line_bringup' / 'moveit_system_status_node.py'
        ).read_text(encoding='utf-8')
        self.assertIn("if __name__ == '__main__':", source)
        self.assertTrue(source.rstrip().endswith('main()'))


if __name__ == '__main__':
    unittest.main()

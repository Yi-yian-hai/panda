#!/usr/bin/env python3
"""Validate the corrected three-MoveIt-system contract."""

from copy import deepcopy
from pathlib import Path
import sys
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from production_line_bringup.moveit_system_profiles import (  # noqa: E402
    ProfileValidationError,
    validate_moveit_system_profiles,
)


class TestMoveItSystemProfiles(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.path = ROOT / 'config' / 'moveit_system_profiles.yaml'
        cls.profile = yaml.safe_load(cls.path.read_text(encoding='utf-8'))

    def test_exactly_three_correct_systems(self):
        validated = validate_moveit_system_profiles(self.profile)
        self.assertEqual(set(validated['moveit_systems']), {
            'robot1_moveit', 'robot2_robot3_joint_moveit', 'mobile_arm_moveit'
        })
        self.assertNotIn('robot2_moveit', validated['moveit_systems'])
        self.assertNotIn('robot3_moveit', validated['moveit_systems'])

    def test_robot1_is_standalone_and_does_not_contain_robot2_or_robot3(self):
        system = self.profile['moveit_systems']['robot1_moveit']
        self.assertEqual(system['type'], 'standalone_arm')
        self.assertEqual(system['member_robots'], ['robot1'])
        self.assertEqual(system['planning_groups']['arm'], 'ur_manipulator')

    def test_robot2_and_robot3_share_one_joint_system_and_three_groups(self):
        robots = self.profile['robots']
        self.assertEqual(
            robots['robot2']['moveit_system'], robots['robot3']['moveit_system']
        )
        system = self.profile['moveit_systems']['robot2_robot3_joint_moveit']
        self.assertEqual(set(system['member_robots']), {'robot2', 'robot3'})
        self.assertEqual(system['planning_groups'], {
            'robot2_arm': 'left_ur_manipulator',
            'robot3_arm': 'right_ur_manipulator',
            'dual_arm': 'dual_arm',
        })
        self.assertNotIn('move_group', robots['robot2'])
        self.assertNotIn('move_group', robots['robot3'])

    def test_robot2_and_robot3_controllers_remain_independent(self):
        robot2 = self.profile['robots']['robot2']
        robot3 = self.profile['robots']['robot3']
        self.assertEqual(robot2['controller_manager'], '/robot2/controller_manager')
        self.assertEqual(robot3['controller_manager'], '/robot3/controller_manager')
        self.assertNotEqual(robot2['controller_manager'], robot3['controller_manager'])
        self.assertNotEqual(robot2['arm_controller'], robot3['arm_controller'])
        self.assertNotEqual(robot2['gripper_controller'], robot3['gripper_controller'])

    def test_frames_match_current_robot_descriptions(self):
        expected = {
            'robot1': ('base_link', 'tool0'),
            'robot2': ('left_base_link', 'left_tool0'),
            'robot3': ('right_base_link', 'right_tool0'),
        }
        for robot_id, frames in expected.items():
            robot = self.profile['robots'][robot_id]
            self.assertEqual((robot['base_frame'], robot['tool_frame']), frames)

    def test_mobile_system_and_navigation_are_disabled_templates(self):
        system = self.profile['moveit_systems']['mobile_arm_moveit']
        self.assertFalse(system['enabled'])
        self.assertFalse(system['navigation']['enabled'])
        self.assertEqual(system['navigation']['global_frame'], 'map')
        self.assertEqual(system['navigation']['odom_frame'], 'odom')
        self.assertEqual(self.profile['robots']['mobile_arm']['tool_frame'], 'tool0')

    def test_every_execution_flag_is_false(self):
        for system in self.profile['moveit_systems'].values():
            self.assertIs(system['execution_enabled'], False)

    def test_duplicate_enabled_namespace_is_rejected(self):
        broken = deepcopy(self.profile)
        broken['moveit_systems']['robot2_robot3_joint_moveit']['namespace'] = '/robot1_moveit'
        with self.assertRaises(ProfileValidationError) as context:
            validate_moveit_system_profiles(broken)
        self.assertIn('DUPLICATE_SYSTEM_NAMESPACE', context.exception.reasons)

    def test_split_robot2_moveit_system_is_rejected(self):
        broken = deepcopy(self.profile)
        broken['moveit_systems']['robot2_moveit'] = deepcopy(
            broken['moveit_systems']['robot1_moveit']
        )
        with self.assertRaises(ProfileValidationError) as context:
            validate_moveit_system_profiles(broken)
        self.assertIn('UNEXPECTED_MOVEIT_SYSTEM', context.exception.reasons)

    def test_enabled_mobile_requires_navigation_frames(self):
        broken = deepcopy(self.profile)
        mobile = broken['moveit_systems']['mobile_arm_moveit']
        mobile['enabled'] = True
        mobile['navigation']['enabled'] = True
        mobile['navigation']['odom_frame'] = ''
        with self.assertRaises(ProfileValidationError) as context:
            validate_moveit_system_profiles(broken)
        self.assertIn('MOBILE_NAVIGATION_FIELDS_REQUIRED', context.exception.reasons)

    def test_empty_planning_group_is_rejected(self):
        broken = deepcopy(self.profile)
        broken['moveit_systems']['robot1_moveit']['planning_groups']['arm'] = ''
        with self.assertRaises(ProfileValidationError) as context:
            validate_moveit_system_profiles(broken)
        self.assertIn('EMPTY_PLANNING_GROUP', context.exception.reasons)


if __name__ == '__main__':
    unittest.main()

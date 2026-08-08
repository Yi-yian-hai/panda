#!/usr/bin/env python3
"""Static safety contracts for the two read-only MoveIt systems."""

from pathlib import Path
import unittest

import yaml


WORKSPACE_SRC = Path(__file__).resolve().parents[2]
BRINGUP = WORKSPACE_SRC / 'production_line_bringup'
MOVEIT = WORKSPACE_SRC / 'ur5e_gripper_moveit_config'
ROBOT1_LAUNCH = MOVEIT / 'launch' / 'robot1_moveit_namespaced.launch.py'
JOINT_LAUNCH = MOVEIT / 'launch' / 'robot2_robot3_moveit_namespaced.launch.py'
AGGREGATE_LAUNCH = BRINGUP / 'launch' / 'two_moveit_systems_readonly.launch.py'
ROBOT1_CONTROLLERS = (
    MOVEIT / 'config' / 'robot1_namespaced_moveit_controllers.yaml'
)


def required_text(path):
    if not path.is_file():
        raise AssertionError(f'required artifact missing: {path.name}')
    return path.read_text(encoding='utf-8')


def controller_actions(path):
    data = yaml.safe_load(required_text(path))
    return {
        f"{name.rstrip('/')}/{data[name]['action_ns'].lstrip('/')}"
        for name in data['controller_names']
    }


class TestTwoMoveItSystemsReadonly(unittest.TestCase):

    def test_robot1_namespaced_launch_exists(self):
        self.assertTrue(ROBOT1_LAUNCH.is_file())

    def test_joint_namespaced_launch_exists(self):
        self.assertTrue(JOINT_LAUNCH.is_file())

    def test_aggregate_readonly_launch_exists(self):
        self.assertTrue(AGGREGATE_LAUNCH.is_file())

    def test_robot1_namespace_default_is_isolated(self):
        text = required_text(ROBOT1_LAUNCH)
        self.assertIn("'moveit_namespace', default_value='/robot1_moveit'", text)

    def test_joint_namespace_default_is_isolated(self):
        text = required_text(JOINT_LAUNCH)
        self.assertIn(
            "'moveit_namespace', default_value='/robot2_robot3_moveit'", text
        )

    def test_move_group_nodes_have_distinct_namespace_defaults(self):
        robot1 = required_text(ROBOT1_LAUNCH)
        joint = required_text(JOINT_LAUNCH)
        self.assertIn("namespace=LaunchConfiguration('moveit_namespace')", robot1)
        self.assertIn("namespace=LaunchConfiguration('moveit_namespace')", joint)
        self.assertNotEqual('/robot1_moveit', '/robot2_robot3_moveit')

    def test_no_launch_creates_root_move_group(self):
        for path in (ROBOT1_LAUNCH, JOINT_LAUNCH, AGGREGATE_LAUNCH):
            text = required_text(path)
            self.assertNotIn("namespace='/'", text)
            self.assertNotIn('namespace="/"', text)

    def test_no_robot2_moveit_node_is_created(self):
        text = required_text(ROBOT1_LAUNCH) + required_text(JOINT_LAUNCH)
        self.assertNotIn('/robot2_moveit', text)

    def test_no_robot3_moveit_node_is_created(self):
        text = required_text(ROBOT1_LAUNCH) + required_text(JOINT_LAUNCH)
        self.assertNotIn('/robot3_moveit', text)

    def test_robot1_group_remains_ur_manipulator(self):
        srdf = required_text(MOVEIT / 'srdf' / 'ur5e_gripper.srdf.xacro')
        self.assertIn('ur_manipulator', srdf)

    def test_joint_group_contains_left_arm(self):
        srdf = required_text(MOVEIT / 'srdf' / 'robot2_robot3_moveit.srdf.xacro')
        self.assertIn('name="left_ur_manipulator"', srdf)

    def test_joint_group_contains_right_arm(self):
        srdf = required_text(MOVEIT / 'srdf' / 'robot2_robot3_moveit.srdf.xacro')
        self.assertIn('name="right_ur_manipulator"', srdf)

    def test_joint_group_contains_dual_arm(self):
        srdf = required_text(MOVEIT / 'srdf' / 'robot2_robot3_moveit.srdf.xacro')
        self.assertIn('name="dual_arm"', srdf)

    def test_robot2_and_robot3_share_semantic_parameter(self):
        text = required_text(JOINT_LAUNCH)
        self.assertEqual(text.count('semantic_content = Command'), 1)
        self.assertEqual(text.count('robot_description_semantic = {'), 1)

    def test_robot2_and_robot3_share_one_planning_scene(self):
        text = required_text(JOINT_LAUNCH)
        self.assertEqual(text.count('executable="move_group"'), 1)
        self.assertEqual(text.count('scene_monitor = {'), 1)

    def test_robot1_controller_actions_are_absolute_and_unpolluted(self):
        self.assertEqual(controller_actions(ROBOT1_CONTROLLERS), {
            '/robot1/ur5e_arm_controller/follow_joint_trajectory',
            '/robot1/gripper_controller/gripper_cmd',
        })

    def test_robot2_controller_actions_are_absolute_and_unpolluted(self):
        actions = controller_actions(
            MOVEIT / 'config' / 'robot2_robot3_moveit_controllers.yaml'
        )
        self.assertIn(
            '/robot2/left_ur5e_arm_controller/follow_joint_trajectory', actions
        )
        self.assertIn('/robot2/left_gripper_controller/gripper_cmd', actions)

    def test_robot3_controller_actions_are_absolute_and_unpolluted(self):
        actions = controller_actions(
            MOVEIT / 'config' / 'robot2_robot3_moveit_controllers.yaml'
        )
        self.assertIn(
            '/robot3/right_ur5e_arm_controller/follow_joint_trajectory', actions
        )
        self.assertIn('/robot3/right_gripper_controller/gripper_cmd', actions)

    def test_execution_is_disabled_by_default_in_all_new_launches(self):
        for path in (ROBOT1_LAUNCH, JOINT_LAUNCH, AGGREGATE_LAUNCH):
            text = required_text(path)
            self.assertIn(
                "'allow_trajectory_execution', default_value='false'", text
            )

    def test_aggregate_launch_does_not_start_mobile_arm(self):
        self.assertNotIn('mobile_arm', required_text(AGGREGATE_LAUNCH))

    def test_aggregate_launch_does_not_start_controller_manager(self):
        text = required_text(AGGREGATE_LAUNCH)
        self.assertNotIn("package='controller_manager'", text)
        self.assertNotIn('controller_manager/spawner', text)

    def test_aggregate_launch_does_not_start_gripper_control(self):
        text = required_text(AGGREGATE_LAUNCH)
        self.assertNotIn('GripperCommand', text)
        self.assertNotIn('gripper_controller', text)

    def test_status_node_has_no_moveit_action_client(self):
        source = required_text(
            BRINGUP / 'production_line_bringup' / 'moveit_system_status_node.py'
        )
        for token in ('ActionClient', 'MoveGroupInterface', 'GetMotionPlan'):
            self.assertNotIn(token, source)

    def test_joint_state_sources_are_explicit(self):
        self.assertIn(
            '("joint_states", "/joint_states")', required_text(ROBOT1_LAUNCH)
        )
        self.assertIn(
            '("joint_states", "/joint_states")',
            required_text(JOINT_LAUNCH),
        )

    def test_outfeed_photoeye_and_test_model_remain_protected(self):
        launch = required_text(
            BRINGUP / 'launch' / 'split_three_ur5e_transfer_conveyor.launch.py'
        )
        spawn_script = required_text(
            BRINGUP / 'scripts' / 'spawn_outfeed_mcb_test.sh'
        )
        self.assertIn('outfeed_photoeye', launch)
        self.assertIn('dg_mcb_outfeed_test', spawn_script)


if __name__ == '__main__':
    unittest.main()

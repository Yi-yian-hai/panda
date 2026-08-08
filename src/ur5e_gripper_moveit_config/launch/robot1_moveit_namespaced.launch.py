"""Start only Robot1's execution-disabled MoveIt node in its own namespace."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from ur_moveit_config.launch_common import load_yaml


def launch_setup(context):
    moveit_namespace = LaunchConfiguration('moveit_namespace')
    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool
    )
    allow_trajectory_execution = ParameterValue(
        LaunchConfiguration('allow_trajectory_execution'), value_type=bool
    )

    robot_description = {
        'robot_description': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ',
                FindPackageShare('ur5e_gripper_moveit_config'),
                '/urdf/ur5e_gripper.urdf.xacro',
            ]),
            value_type=str,
        )
    }
    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ',
                FindPackageShare('ur5e_gripper_moveit_config'),
                '/srdf/ur5e_gripper.srdf.xacro',
            ]),
            value_type=str,
        )
    }
    robot_description_kinematics = os.path.join(
        FindPackageShare('ur5e_gripper_moveit_config').perform(context),
        'config', 'kinematics.yaml',
    )
    robot_description_planning = {
        'robot_description_planning': load_yaml(
            'ur5e_gripper_moveit_config', 'config/joint_limits.yaml'
        )
    }

    ompl = load_yaml(
        'ur5e_gripper_moveit_config', 'config/ompl_planning.yaml'
    )
    planning_pipeline = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'move_group': {
            'planning_plugin': 'ompl_interface/OMPLPlanner',
            'request_adapters': (
                'default_planner_request_adapters/AddTimeOptimalParameterization '
                'default_planner_request_adapters/FixWorkspaceBounds '
                'default_planner_request_adapters/FixStartStateBounds '
                'default_planner_request_adapters/FixStartStateCollision '
                'default_planner_request_adapters/FixStartStatePathConstraints'
            ),
            'start_state_max_bounds_error': 0.1,
            **ompl,
        },
    }

    controllers = load_yaml(
        'ur5e_gripper_moveit_config',
        'config/robot1_namespaced_moveit_controllers.yaml',
    )
    controller_config = {
        'moveit_simple_controller_manager': controllers,
        'moveit_controller_manager': (
            'moveit_simple_controller_manager/MoveItSimpleControllerManager'
        ),
        'moveit_manage_controllers': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }
    scene_monitor = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'publish_robot_description': True,
        'publish_robot_description_semantic': True,
    }

    move_group = Node(
        package='moveit_ros_move_group',
        executable="move_group",
        name='move_group',
        namespace=LaunchConfiguration('moveit_namespace'),
        output='screen',
        remappings=[("joint_states", "/joint_states")],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            planning_pipeline,
            controller_config,
            scene_monitor,
            {
                'use_sim_time': use_sim_time,
                'allow_trajectory_execution': allow_trajectory_execution,
            },
        ],
    )
    return [move_group]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'moveit_namespace', default_value='/robot1_moveit'
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'allow_trajectory_execution', default_value='false'
        ),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])

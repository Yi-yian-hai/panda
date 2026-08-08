"""Start only the joint Robot2+Robot3 MoveIt node in its own namespace."""

import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ur_moveit_config.launch_common import load_yaml


def local_to_world(origin, local_x, local_y):
    yaw = float(origin['yaw'])
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return (
        float(origin['x']) + cosine * local_x - sine * local_y,
        float(origin['y']) + sine * local_x + cosine * local_y,
    )


def launch_setup(_context):
    robot_share = get_package_share_directory('ur5e_gripper_moveit_config')
    warehouse_share = get_package_share_directory('production_line_bringup')
    with (Path(warehouse_share) / 'config' / 'warehouse_layout.yaml').open(
        'r', encoding='utf-8'
    ) as stream:
        layout = yaml.safe_load(stream)

    assembly = layout['zones']['assembly']['origin']
    robot2_x, robot2_y = local_to_world(assembly, 0.0, 0.78)
    robot3_x, robot3_y = local_to_world(assembly, 0.0, -0.78)
    robot2_yaw = float(assembly['yaw']) - math.pi / 2.0
    robot3_yaw = float(assembly['yaw']) + math.pi / 2.0
    robot2_x += 0.21628454327583313
    robot2_y += 0.4050235450267792
    robot3_x += -0.20884574949741364
    robot3_y += 0.3011266887187958

    robot_description = {
        'robot_description': ParameterValue(
            Command([
                FindExecutable(name='xacro'), ' ',
                os.path.join(robot_share, 'urdf', 'robot2_robot3_moveit.urdf.xacro'), ' ',
                f'robot2_x:={robot2_x:.9f}', ' ',
                f'robot2_y:={robot2_y:.9f}', ' ',
                f'robot2_yaw:={robot2_yaw:.9f}', ' ',
                f'robot3_x:={robot3_x:.9f}', ' ',
                f'robot3_y:={robot3_y:.9f}', ' ',
                f'robot3_yaw:={robot3_yaw:.9f}', ' ',
                'sim_gazebo:=false',
            ]),
            value_type=str,
        )
    }
    semantic_content = Command([
        FindExecutable(name='xacro'), ' ',
        os.path.join(robot_share, 'srdf', 'robot2_robot3_moveit.srdf.xacro'),
    ])
    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(
            semantic_content, value_type=str
        )
    }
    kinematics_file = os.path.join(
        robot_share, 'config', 'robot2_robot3_kinematics.yaml'
    )

    ompl = load_yaml(
        'ur5e_gripper_moveit_config',
        'config/robot2_robot3_ompl_planning.yaml',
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
        'config/robot2_robot3_moveit_controllers.yaml',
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
            kinematics_file,
            planning_pipeline,
            controller_config,
            scene_monitor,
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'allow_trajectory_execution': ParameterValue(
                    LaunchConfiguration('allow_trajectory_execution'),
                    value_type=bool,
                ),
            },
        ],
    )
    return [move_group]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'moveit_namespace', default_value='/robot2_robot3_moveit'
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'allow_trajectory_execution', default_value='false'
        ),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])

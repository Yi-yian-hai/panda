"""Run two isolated MoveIt systems plus read-only status, never execution."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    moveit_share = get_package_share_directory('ur5e_gripper_moveit_config')
    bringup_share = get_package_share_directory('production_line_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    allow_execution = LaunchConfiguration('allow_trajectory_execution')
    start_rviz = LaunchConfiguration('start_rviz')

    robot1_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            moveit_share, 'launch', 'robot1_moveit_namespaced.launch.py'
        )),
        condition=IfCondition(LaunchConfiguration('start_robot1_moveit')),
        launch_arguments={
            'moveit_namespace': '/robot1_moveit',
            'use_sim_time': use_sim_time,
            'allow_trajectory_execution': allow_execution,
            'start_rviz': start_rviz,
        }.items(),
    )
    joint_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            moveit_share,
            'launch',
            'robot2_robot3_moveit_namespaced.launch.py',
        )),
        condition=IfCondition(
            LaunchConfiguration('start_robot2_robot3_moveit')
        ),
        launch_arguments={
            'moveit_namespace': '/robot2_robot3_moveit',
            'use_sim_time': use_sim_time,
            'allow_trajectory_execution': allow_execution,
            'start_rviz': start_rviz,
        }.items(),
    )
    status = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            bringup_share, 'launch', 'moveit_system_status.launch.py'
        )),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'start_robot1_moveit', default_value='true'
        ),
        DeclareLaunchArgument(
            'start_robot2_robot3_moveit', default_value='true'
        ),
        DeclareLaunchArgument(
            'allow_trajectory_execution', default_value='false'
        ),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        robot1_moveit,
        joint_moveit,
        status,
    ])

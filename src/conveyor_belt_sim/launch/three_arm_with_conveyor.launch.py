#!/usr/bin/env python3

import os

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def prepend_environment_path(new_path, old_value):
    """Put our path first while preserving the existing environment."""

    if old_value:
        return new_path + os.pathsep + old_value

    return new_path


def generate_launch_description():

    conveyor_share = get_package_share_directory(
        "conveyor_belt_sim"
    )

    three_arm_share = get_package_share_directory(
        "ur5e_gripper_moveit_config"
    )

    conveyor_model_directory = os.path.join(
        conveyor_share,
        "models",
    )

    conveyor_plugin_directory = os.path.join(
        get_package_prefix("ros2_conveyorbelt"),
        "lib",
    )

    conveyor_model_file = os.path.join(
        conveyor_share,
        "models",
        "dg_conveyor_belt",
        "model.sdf",
    )

    three_arm_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                three_arm_share,
                "launch",
                "three_ur5e_gripper_sim_control.launch.py",
            )
        )
    )

    spawn_conveyor = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_dg_conveyor_belt",
        output="screen",
        arguments=[
            "-entity",
            "dg_conveyor_belt",
            "-file",
            conveyor_model_file,
            "-x",
            LaunchConfiguration("conveyor_x"),
            "-y",
            LaunchConfiguration("conveyor_y"),
            "-z",
            LaunchConfiguration("conveyor_z"),
            "-Y",
            LaunchConfiguration("conveyor_yaw"),
            "-timeout",
            "60.0",
        ],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable(
                "GAZEBO_MODEL_PATH",
                prepend_environment_path(
                    conveyor_model_directory,
                    os.environ.get(
                        "GAZEBO_MODEL_PATH",
                        "",
                    ),
                ),
            ),

            SetEnvironmentVariable(
                "GAZEBO_PLUGIN_PATH",
                prepend_environment_path(
                    conveyor_plugin_directory,
                    os.environ.get(
                        "GAZEBO_PLUGIN_PATH",
                        "",
                    ),
                ),
            ),

            DeclareLaunchArgument(
                "conveyor_x",
                default_value="4.0",
                description=(
                    "Conveyor X position in the Gazebo world."
                ),
            ),

            DeclareLaunchArgument(
                "conveyor_y",
                default_value="0.0",
                description=(
                    "Conveyor Y position in the Gazebo world."
                ),
            ),

            DeclareLaunchArgument(
                "conveyor_z",
                default_value="0.0",
                description=(
                    "Conveyor Z position in the Gazebo world."
                ),
            ),

            DeclareLaunchArgument(
                "conveyor_yaw",
                default_value="0.0",
                description=(
                    "Conveyor yaw rotation in radians."
                ),
            ),

            three_arm_launch,

            TimerAction(
                period=12.0,
                actions=[
                    spawn_conveyor,
                ],
            ),
        ]
    )

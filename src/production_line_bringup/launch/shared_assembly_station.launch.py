#!/usr/bin/env python3

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    model_file = (
        Path(get_package_share_directory("conveyor_belt_sim"))
        / "models"
        / "dg_shared_assembly_station"
        / "model.sdf"
    )

    spawn_station = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_dg_shared_assembly_station",
        output="screen",
        arguments=[
            "-entity",
            "dg_shared_assembly_station",
            "-file",
            str(model_file),
            "-x",
            "-1.1104999780654907",
            "-y",
            "-0.38683709502220154",
            "-z",
            "0.0",
            "-Y",
            "1.5707963267948966",
            "-timeout",
            "120",
        ],
    )

    return LaunchDescription([spawn_station])

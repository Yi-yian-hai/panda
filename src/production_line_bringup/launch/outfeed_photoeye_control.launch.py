#!/usr/bin/env python3

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def generate_launch_description():
    conveyor_share = Path(
        get_package_share_directory("conveyor_belt_sim")
    )

    photoeye_sdf = str(
        conveyor_share
        / "models"
        / "dg_outfeed_photoeye"
        / "model.sdf"
    )

    spawn_photoeye = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_outfeed_photoeye",
        output="screen",
        arguments=[
            "-entity",
            "outfeed_photoeye",
            "-file",
            photoeye_sdf,
            "-x",
            "-1.36",
            "-y",
            "-0.80",
            "-z",
            "0.78",
        ],
    )

    auto_stop_node = Node(
        package="production_line_control",
        executable="outfeed_auto_stop_node",
        name="outfeed_auto_stop",
        output="screen",
        emulate_tty=True,
    )

    start_control_after_sensor = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_photoeye,
            on_exit=[
                LogInfo(
                    msg=(
                        "outfeed光电传感器生成结束，"
                        "启动自动停车节点"
                    )
                ),
                auto_stop_node,
            ],
        )
    )

    return LaunchDescription(
        [
            start_control_after_sensor,
            spawn_photoeye,
        ]
    )

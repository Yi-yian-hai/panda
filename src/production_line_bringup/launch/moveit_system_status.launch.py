"""Launch the read-only three-system MoveIt status publisher."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('production_line_bringup')
    default_profile = os.path.join(share, 'config', 'moveit_system_profiles.yaml')
    default_config = os.path.join(share, 'config', 'moveit_system_status.yaml')
    arguments = [
        DeclareLaunchArgument('config_file', default_value=default_config),
        DeclareLaunchArgument('profile_path', default_value=default_profile),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
    ]
    node = Node(
        package='production_line_bringup', executable='moveit_system_status_node',
        name='moveit_system_status', output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {
                'profile_path': LaunchConfiguration('profile_path'),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
            },
        ],
    )
    return LaunchDescription(arguments + [node])

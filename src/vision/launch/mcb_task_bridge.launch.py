"""Launch the robot-neutral, perception-only MCB task bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('vision'), 'config', 'mcb_task_bridge.yaml'
    )
    arguments = [
        DeclareLaunchArgument('config_file', default_value=config),
        DeclareLaunchArgument('task_frame', default_value='world'),
        DeclareLaunchArgument('object_id', default_value='mcb_primary'),
        DeclareLaunchArgument('source_sensor', default_value='robot3_overhead_rgbd'),
        DeclareLaunchArgument('observation_topic', default_value='/task_perception/object_observations'),
        DeclareLaunchArgument('candidate_topic', default_value='/task_perception/grasp_candidates'),
        DeclareLaunchArgument('maximum_observation_age_sec', default_value='0.5'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
    ]
    node = Node(
        package='vision', executable='mcb_task_bridge', name='mcb_task_bridge',
        output='screen', parameters=[
            LaunchConfiguration('config_file'),
            {
                'task_frame': LaunchConfiguration('task_frame'),
                'object_id': LaunchConfiguration('object_id'),
                'source_sensor': LaunchConfiguration('source_sensor'),
                'observation_topic': LaunchConfiguration('observation_topic'),
                'candidate_topic': LaunchConfiguration('candidate_topic'),
                'maximum_observation_age_sec': ParameterValue(
                    LaunchConfiguration('maximum_observation_age_sec'), value_type=float
                ),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
            },
        ],
    )
    return LaunchDescription(arguments + [node])

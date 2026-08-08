"""启动MCB视觉识别第一版节点。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('vision'),
        'config',
        'mcb_vision_v1.yaml',
    )
    argument_defaults = (
        ('model_path', ''),
        ('image_topic', ''),
        ('target_class_name', 'cube'),
        ('confidence_threshold', '0.50'),
        ('device', 'cpu'),
        ('annotated_image_topic', '/vision/mcb/annotated_image'),
        ('target_topic', '/vision/mcb/target_2d'),
        ('valid_topic', '/vision/mcb/valid'),
        ('orientation_valid_topic', '/vision/mcb/orientation_valid'),
        ('detection_topic', '/vision/mcb/detection_2d'),
        ('stability_window', '1'),
        ('publish_annotated_image', 'true'),
        ('use_sim_time', 'true'),
    )
    declared_arguments = [
        DeclareLaunchArgument(name, default_value=default)
        for name, default in argument_defaults
    ]
    parameter_overrides = {
        'model_path': LaunchConfiguration('model_path'),
        'image_topic': LaunchConfiguration('image_topic'),
        'target_class_name': LaunchConfiguration('target_class_name'),
        'confidence_threshold': ParameterValue(
            LaunchConfiguration('confidence_threshold'),
            value_type=float,
        ),
        'device': LaunchConfiguration('device'),
        'annotated_image_topic': LaunchConfiguration(
            'annotated_image_topic'
        ),
        'target_topic': LaunchConfiguration('target_topic'),
        'valid_topic': LaunchConfiguration('valid_topic'),
        'orientation_valid_topic': LaunchConfiguration(
            'orientation_valid_topic'
        ),
        'detection_topic': LaunchConfiguration('detection_topic'),
        'stability_window': ParameterValue(
            LaunchConfiguration('stability_window'),
            value_type=int,
        ),
        'publish_annotated_image': ParameterValue(
            LaunchConfiguration('publish_annotated_image'),
            value_type=bool,
        ),
        'use_sim_time': ParameterValue(
            LaunchConfiguration('use_sim_time'),
            value_type=bool,
        ),
    }
    node = Node(
        package='vision',
        executable='mcb_vision',
        name='mcb_vision_node',
        output='screen',
        parameters=[config_file, parameter_overrides],
    )
    return LaunchDescription(declared_arguments + [node])

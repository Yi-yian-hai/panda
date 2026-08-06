"""Compose existing RGB detection with 3D perception; do not start a camera."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('vision')
    defaults = (
        ('model_path', ''),
        ('target_class_name', 'cube'),
        ('confidence_threshold', '0.50'),
        ('device', 'cpu'),
        ('image_topic', '/robot3_vision/color/image_raw'),
        ('depth_topic', '/robot3_vision/depth/image_raw'),
        ('camera_info_topic', '/robot3_vision/depth/camera_info'),
        ('color_camera_info_topic', '/robot3_vision/color/camera_info'),
        ('world_frame', 'world'),
        ('working_plane_z', '0.741'),
        ('angled_grasp_enabled', 'true'),
        ('use_sim_time', 'true'),
    )
    arguments = [DeclareLaunchArgument(name, default_value=value) for name, value in defaults]
    vision_2d = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mcb_vision_v1.launch.py')),
        launch_arguments={
            'model_path': LaunchConfiguration('model_path'),
            'target_class_name': LaunchConfiguration('target_class_name'),
            'confidence_threshold': LaunchConfiguration('confidence_threshold'),
            'device': LaunchConfiguration('device'),
            'image_topic': LaunchConfiguration('image_topic'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )
    vision_3d = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mcb_3d_grasp.launch.py')),
        launch_arguments={
            'depth_topic': LaunchConfiguration('depth_topic'),
            'camera_info_topic': LaunchConfiguration('camera_info_topic'),
            'color_camera_info_topic': LaunchConfiguration('color_camera_info_topic'),
            'world_frame': LaunchConfiguration('world_frame'),
            'working_plane_z': LaunchConfiguration('working_plane_z'),
            'angled_grasp_enabled': LaunchConfiguration('angled_grasp_enabled'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items(),
    )
    return LaunchDescription(arguments + [vision_2d, vision_3d])

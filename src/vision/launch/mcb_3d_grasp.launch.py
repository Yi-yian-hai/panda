"""Launch the perception-only MCB 3D measurement and grasp-candidate node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('vision'), 'config', 'mcb_3d_grasp.yaml'
    )
    string_defaults = (
        ('config_file', config_file),
        ('detection_topic', '/vision/mcb/detection_2d'),
        ('legacy_target_topic', '/vision/mcb/target_2d'),
        ('depth_topic', '/robot3_vision/depth/image_raw'),
        ('color_camera_info_topic', '/robot3_vision/color/camera_info'),
        ('camera_info_topic', '/robot3_vision/depth/camera_info'),
        ('camera_frame', 'robot3_vision_camera_optical_frame'),
        ('world_frame', 'world'),
        ('gripper_closing_axis', 'x'),
    )
    float_defaults = (
        ('sync_slop_sec', '0.10'),
        ('max_detection_age_sec', '0.30'),
        ('min_depth_m', '0.10'),
        ('max_depth_m', '4.00'),
        ('depth_scale', '0.001'),
        ('bbox_inner_margin_ratio', '0.10'),
        ('depth_mad_threshold', '3.5'),
        ('working_plane_z', '0.741'),
        ('minimum_object_height', '0.005'),
        ('maximum_object_height', '0.20'),
        ('minimum_detection_confidence', '0.50'),
        ('minimum_measurement_score', '0.60'),
        ('maximum_tilt_deg', '45.0'),
        ('gripper_max_opening_m', '0.085'),
        ('gripper_opening_safety_margin_m', '0.005'),
        ('gripper_axis_offset_rad', '0.0'),
        ('gripper_pregrasp_distance_m', '0.120'),
        ('gripper_retreat_distance_m', '0.100'),
    )
    int_defaults = (
        ('sync_queue_size', '10'),
        ('minimum_valid_points', '100'),
        ('point_sampling_step', '2'),
    )
    bool_defaults = (
        ('angled_grasp_enabled', 'true'),
        ('publish_debug_markers', 'true'),
        ('publish_debug_pointcloud', 'false'),
        ('use_sim_time', 'true'),
    )
    all_defaults = (
        string_defaults + float_defaults + int_defaults + bool_defaults
    )
    arguments = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in all_defaults
    ]
    parameters = {
        'detection_topic': LaunchConfiguration('detection_topic'),
        'legacy_target_topic': LaunchConfiguration('legacy_target_topic'),
        'depth_topic': LaunchConfiguration('depth_topic'),
        'color_camera_info_topic': LaunchConfiguration('color_camera_info_topic'),
        'depth_camera_info_topic': LaunchConfiguration('camera_info_topic'),
        'camera_frame': LaunchConfiguration('camera_frame'),
        'world_frame': LaunchConfiguration('world_frame'),
        'gripper.closing_axis': LaunchConfiguration('gripper_closing_axis'),
        'use_sim_time': ParameterValue(
            LaunchConfiguration('use_sim_time'), value_type=bool
        ),
    }
    for name, unused_default in float_defaults:
        parameter_name = {
            'gripper_max_opening_m': 'gripper.max_opening_m',
            'gripper_opening_safety_margin_m':
                'gripper.opening_safety_margin_m',
            'gripper_axis_offset_rad': 'gripper.gripper_axis_offset_rad',
            'gripper_pregrasp_distance_m':
                'gripper.pregrasp_distance_m',
            'gripper_retreat_distance_m':
                'gripper.retreat_distance_m',
        }.get(name, name)
        parameters[parameter_name] = ParameterValue(
            LaunchConfiguration(name), value_type=float
        )
    for name, unused_default in int_defaults:
        parameters[name] = ParameterValue(
            LaunchConfiguration(name), value_type=int
        )
    for name, unused_default in bool_defaults:
        parameters[name] = ParameterValue(
            LaunchConfiguration(name), value_type=bool
        )
    node = Node(
        package='vision', executable='mcb_3d_grasp', name='mcb_3d_grasp_node',
        output='screen',
        parameters=[LaunchConfiguration('config_file'), parameters],
    )
    return LaunchDescription(arguments + [node])

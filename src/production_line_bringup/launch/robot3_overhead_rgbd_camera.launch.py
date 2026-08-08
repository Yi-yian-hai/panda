"""生成固定俯视RGB-D相机；默认认为Gazebo已由外部启动。"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model_file = (
        Path(get_package_share_directory('conveyor_belt_sim'))
        / 'models'
        / 'dg_robot3_overhead_rgbd_camera'
        / 'model.sdf'
    )
    if not model_file.is_file():
        raise FileNotFoundError('找不到俯视RGB-D相机模型：{0}'.format(model_file))

    camera_x = LaunchConfiguration('camera_x')
    camera_y = LaunchConfiguration('camera_y')
    camera_z = LaunchConfiguration('camera_z')
    camera_roll = LaunchConfiguration('camera_roll')
    camera_pitch = LaunchConfiguration('camera_pitch')
    camera_yaw = LaunchConfiguration('camera_yaw')
    entity_name = LaunchConfiguration('entity_name')
    camera_namespace = LaunchConfiguration('camera_namespace')

    argument_defaults = (
        ('camera_x', '-1.1105'),
        ('camera_y', '-0.6100'),
        ('camera_z', '1.80'),
        ('camera_roll', '0.0'),
        ('camera_pitch', '1.5707963267948966'),
        ('camera_yaw', '-1.5707963267948966'),
        ('entity_name', 'dg_robot3_overhead_rgbd_camera'),
        ('camera_namespace', '/robot3_vision'),
    )
    declared_arguments = [
        DeclareLaunchArgument(name, default_value=default)
        for name, default in argument_defaults
    ]

    spawn_camera = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_robot3_overhead_rgbd_camera',
        output='screen',
        arguments=[
            '-entity', entity_name,
            '-file', str(model_file),
            '-robot_namespace', camera_namespace,
            '-reference_frame', 'world',
            '-x', camera_x,
            '-y', camera_y,
            '-z', camera_z,
            '-R', camera_roll,
            '-P', camera_pitch,
            '-Y', camera_yaw,
            '-timeout', '120',
        ],
    )

    world_to_camera_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='robot3_vision_world_to_camera_link_tf',
        output='screen',
        arguments=[
            '--x', camera_x,
            '--y', camera_y,
            '--z', camera_z,
            '--roll', camera_roll,
            '--pitch', camera_pitch,
            '--yaw', camera_yaw,
            '--frame-id', 'world',
            '--child-frame-id', 'robot3_vision_camera_link',
        ],
    )

    camera_link_to_optical = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='robot3_vision_camera_link_to_optical_tf',
        output='screen',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '-1.5707963267948966',
            '--pitch', '0.0',
            '--yaw', '-1.5707963267948966',
            '--frame-id', 'robot3_vision_camera_link',
            '--child-frame-id', 'robot3_vision_camera_optical_frame',
        ],
    )

    return LaunchDescription(
        declared_arguments
        + [
            spawn_camera,
            world_to_camera_link,
            camera_link_to_optical,
        ]
    )

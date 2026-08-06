"""Launch finite MCB Gazebo-truth dataset generation; never starts a camera."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = (
        Path(get_package_share_directory("vision"))
        / "config"
        / "mcb_synthetic_dataset.yaml"
    )
    arguments = (
        ("dataset_root", "datasets/mcb_obb_synth_v1"),
        ("num_samples", "1"),
        ("start_index", "0"),
        ("random_seed", "20260805"),
        ("plan_profile", "trial_800"),
        ("rgb_topic", "/robot3_vision/color/image_raw"),
        ("depth_topic", "/robot3_vision/depth/image_raw"),
        ("color_camera_info_topic", "/robot3_vision/color/camera_info"),
        ("camera_frame", "robot3_vision_camera_optical_frame"),
        ("world_frame", "world"),
        ("working_plane_z", "0.741"),
        ("resume", "false"),
        ("lighting_randomization_enabled", "true"),
        ("occlusion_randomization_enabled", "true"),
        ("rgb_augmentation_enabled", "true"),
        ("use_sim_time", "true"),
    )
    declared = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in arguments
    ]
    node = Node(
        package="vision",
        executable="mcb_synthetic_generate",
        name="mcb_synthetic_generator",
        output="screen",
        parameters=[
            str(config),
            {
                name: LaunchConfiguration(name)
                for name, unused_default in arguments
            },
        ],
    )
    return LaunchDescription(declared + [node])

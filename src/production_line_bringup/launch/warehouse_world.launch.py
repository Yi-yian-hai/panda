import os
from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory,
)

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration


def append_existing(paths, existing_value):
    """Append existing colon-separated paths without duplicates."""
    result = []

    for item in paths:
        item = str(item)

        if item and item not in result:
            result.append(item)

    if existing_value:
        for item in existing_value.split(":"):
            item = item.strip()

            if item and item not in result:
                result.append(item)

    return ":".join(result)


def launch_setup(context):
    scene = LaunchConfiguration("scene").perform(context)

    if scene not in {"open", "demo"}:
        raise RuntimeError(
            "scene只能设置为open或demo"
        )

    bringup_share = Path(
        get_package_share_directory(
            "production_line_bringup"
        )
    )

    gazebo_share = Path(
        get_package_share_directory(
            "gazebo_ros"
        )
    )

    workspace = Path(
        os.environ.get(
            "DG_WS",
            "/root/ros2_ws/ur5e_grasp_ws",
        )
    )

    aws_root = (
        workspace
        / "external"
        / "industrial_assets"
        / "aws_small_warehouse"
    )

    aws_models = aws_root / "models"

    world_file = (
        bringup_share
        / "worlds"
        / f"aws_warehouse_{scene}.world"
    )

    if not aws_root.exists():
        raise RuntimeError(
            f"找不到AWS仓库根目录：{aws_root}"
        )

    if not aws_models.exists():
        raise RuntimeError(
            f"找不到AWS模型目录：{aws_models}"
        )

    if not world_file.exists():
        raise RuntimeError(
            f"找不到世界文件：{world_file}"
        )

    model_path = append_existing(
        [
            aws_models,
            bringup_share / "models",
            "/root/.gazebo/models",
            "/usr/share/gazebo-11/models",
        ],
        os.environ.get("GAZEBO_MODEL_PATH", ""),
    )

    # AWS模型的SDF使用file://models/...路径。
    # 因此这里必须加入包含models目录的AWS仓库根目录。
    resource_path = append_existing(
        [
            aws_root,
            "/usr/share/gazebo-11",
        ],
        os.environ.get("GAZEBO_RESOURCE_PATH", ""),
    )

    media_path = append_existing(
        [
            aws_root,
            "/usr/share/gazebo-11",
        ],
        os.environ.get("GAZEBO_MEDIA_PATH", ""),
    )

    set_model_path = SetEnvironmentVariable(
        name="GAZEBO_MODEL_PATH",
        value=model_path,
    )

    set_resource_path = SetEnvironmentVariable(
        name="GAZEBO_RESOURCE_PATH",
        value=resource_path,
    )

    set_media_path = SetEnvironmentVariable(
        name="GAZEBO_MEDIA_PATH",
        value=media_path,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                gazebo_share
                / "launch"
                / "gazebo.launch.py"
            )
        ),
        launch_arguments={
            "world": str(world_file),
            "gui": LaunchConfiguration("gui"),
            "verbose": LaunchConfiguration("verbose"),
        }.items(),
    )

    return [
        set_model_path,
        set_resource_path,
        set_media_path,
        gazebo,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "scene",
            default_value="open",
            description=(
                "open为开放调试版，"
                "demo为完整展示版"
            ),
        ),
        DeclareLaunchArgument(
            "gui",
            default_value="true",
        ),
        DeclareLaunchArgument(
            "verbose",
            default_value="true",
        ),
        OpaqueFunction(
            function=launch_setup
        ),
    ])

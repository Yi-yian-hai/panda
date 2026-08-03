from pathlib import Path

import yaml

from ament_index_python.packages import (
    get_package_share_directory,
)

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    LogInfo,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_conveyor_spawn(
    *,
    entity_name,
    model_file,
    pose,
):
    """创建单段传送带的Gazebo生成节点。"""

    return Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name=f"spawn_{entity_name}",
        output="screen",
        arguments=[
            "-entity",
            entity_name,
            "-robot_namespace",
            f"/{entity_name.replace('dg_transfer_conveyor_', 'transfer_')}",
            "-file",
            str(model_file),
            "-x",
            str(pose["x"]),
            "-y",
            str(pose["y"]),
            "-z",
            str(pose["z"]),
            "-Y",
            str(pose["yaw"]),
            "-timeout",
            "120",
        ],
    )


def generate_launch_description():
    production_share = Path(
        get_package_share_directory(
            "production_line_bringup"
        )
    )

    robot_share = Path(
        get_package_share_directory(
            "ur5e_gripper_moveit_config"
        )
    )

    conveyor_share = Path(
        get_package_share_directory(
            "conveyor_belt_sim"
        )
    )

    layout_file = (
        production_share
        / "config"
        / "transfer_conveyor_layout.yaml"
    )

    with layout_file.open(
        "r",
        encoding="utf-8",
    ) as stream:
        layout = yaml.safe_load(stream)

    segments = layout["transfer_line"]["segments"]

    conveyor_nodes = {}

    for segment_name in (
        "infeed",
        "buffer",
        "outfeed",
    ):
        segment = segments[segment_name]

        model_file = (
            conveyor_share
            / "models"
            / segment["model_name"]
            / "model.sdf"
        )

        if not model_file.is_file():
            raise FileNotFoundError(
                "找不到传送带模型："
                f"{model_file}"
            )

        conveyor_nodes[segment_name] = (
            create_conveyor_spawn(
                entity_name=segment["entity_name"],
                model_file=model_file,
                pose=segment["pose"],
            )
        )

    scene = LaunchConfiguration("scene")
    gui = LaunchConfiguration("gui")
    verbose = LaunchConfiguration("verbose")

    three_robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                robot_share
                / "launch"
                / "split_three_ur5e_sim_control.launch.py"
            )
        ),
        launch_arguments={
            "scene": scene,
            "gui": gui,
            "verbose": verbose,
        }.items(),
    )

    spawn_infeed = conveyor_nodes["infeed"]
    spawn_buffer = conveyor_nodes["buffer"]
    spawn_outfeed = conveyor_nodes["outfeed"]

    photoeye_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                production_share
                / "launch"
                / "outfeed_photoeye_control.launch.py"
            )
        )
    )

    spawn_buffer_after_infeed = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_infeed,
            on_exit=[
                spawn_buffer,
            ],
        )
    )

    spawn_outfeed_after_buffer = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_buffer,
            on_exit=[
                spawn_outfeed,
            ],
        )
    )

    start_photoeye_after_outfeed = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_outfeed,
            on_exit=[
                photoeye_control_launch,
            ],
        )
    )

    wait_for_robot3_ready = ExecuteProcess(
        cmd=[
            "bash",
            "-lc",
            (
                "until ros2 control list_controllers "
                "-c /robot3/controller_manager "
                "2>/dev/null | "
                "grep -q "
                "'right_gripper_controller.*active'; "
                "do sleep 1; done; "
                "sleep 2"
            ),
        ],
        name="wait_for_robot3_ready",
        output="screen",
    )


    electrical_showcase = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "production_line_bringup",
            "spawn_electrical_showcase.sh",
        ],
        name="spawn_electrical_showcase",
        output="screen",
    )

    spawn_infeed_after_robot3_ready = (
        RegisterEventHandler(
            OnProcessExit(
                target_action=wait_for_robot3_ready,
                on_exit=[
                    spawn_infeed,
                    electrical_showcase,
                ],
            )
        )
    )

    summary = LogInfo(
        msg=(
            "\n"
            "===== 三段跨区主输送线布局 =====\n"
            f"infeed : "
            f"x={segments['infeed']['pose']['x']:.6f}, "
            f"y={segments['infeed']['pose']['y']:.6f}, "
            f"yaw={segments['infeed']['pose']['yaw']:.6f}\n"
            f"buffer : "
            f"x={segments['buffer']['pose']['x']:.6f}, "
            f"y={segments['buffer']['pose']['y']:.6f}, "
            f"yaw={segments['buffer']['pose']['yaw']:.6f}\n"
            f"outfeed: "
            f"x={segments['outfeed']['pose']['x']:.6f}, "
            f"y={segments['outfeed']['pose']['y']:.6f}, "
            f"yaw={segments['outfeed']['pose']['yaw']:.6f}\n"
            "生成顺序：infeed → buffer → outfeed"
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scene",
                default_value="open",
                description="仓库场景：open或demo",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="是否启动Gazebo GUI",
            ),
            DeclareLaunchArgument(
                "verbose",
                default_value="false",
                description="是否启用Gazebo详细日志",
            ),
            three_robot_launch,
            summary,
            spawn_buffer_after_infeed,
            spawn_outfeed_after_buffer,
            start_photoeye_after_outfeed,
            spawn_infeed_after_robot3_ready,
            wait_for_robot3_ready,
        ]
    )

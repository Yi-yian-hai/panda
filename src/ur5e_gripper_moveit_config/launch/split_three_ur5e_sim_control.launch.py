import math
import os
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
)

from launch_ros.actions import Node


def local_to_world(origin, local_x, local_y):
    """把区域局部坐标转换为Gazebo world坐标。"""

    yaw = float(origin["yaw"])
    cosine = math.cos(yaw)
    sine = math.sin(yaw)

    world_x = (
        float(origin["x"])
        + cosine * local_x
        - sine * local_y
    )

    world_y = (
        float(origin["y"])
        + sine * local_x
        + cosine * local_y
    )

    return world_x, world_y


def create_spawner(
    controller_name,
    namespace,
):
    """创建一个控制器加载节点。"""

    return Node(
        package="controller_manager",
        executable="spawner",
        name=f"spawn_{controller_name}",
        output="screen",
        arguments=[
            controller_name,
            "--controller-manager",
            f"/{namespace}/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
    )


def create_robot(
    *,
    package_share,
    namespace,
    entity_name,
    ur_name,
    prefix,
    stand_name,
    world_x,
    world_y,
    world_yaw,
    controllers_file,
    joint_state_broadcaster,
    arm_controller,
    gripper_controller,
):
    """创建一台独立Gazebo机械臂所需的全部节点。"""

    xacro_file = os.path.join(
        package_share,
        "urdf",
        "split_ur5e_gripper.urdf.xacro",
    )

    controllers_path = os.path.join(
        package_share,
        "config",
        controllers_file,
    )

    robot_param_node = (
        f"/{namespace}/robot_state_publisher"
    )

    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            xacro_file,
            " ",
            f"entity_name:={entity_name}",
            " ",
            f"ur_name:={ur_name}",
            " ",
            f"prefix:={prefix}",
            " ",
            f"stand_name:={stand_name}",
            " ",
            f"world_x:={world_x:.9f}",
            " ",
            f"world_y:={world_y:.9f}",
            " ",
            "world_z:=0.0",
            " ",
            f"world_yaw:={world_yaw:.9f}",
            " ",
            f"ros_namespace:=/{namespace}",
            " ",
            (
                "robot_param_node:="
                f"{robot_param_node}"
            ),
            " ",
            (
                "controllers_file:="
                f"{controllers_path}"
            ),
        ]
    )

    robot_description = {
        "robot_description": robot_description_content
    }

    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=namespace,
        name="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": True},
        ],
        remappings=[
            ("joint_states", "/joint_states"),
        ],
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name=f"spawn_{entity_name}",
        output="screen",
        arguments=[
            "-entity",
            entity_name,
            "-robot_namespace",
            f"/{namespace}",
            "-topic",
            f"/{namespace}/robot_description",
            "-timeout",
            "120",
        ],
    )

    jsb_spawner = create_spawner(
        joint_state_broadcaster,
        namespace,
    )

    arm_spawner = create_spawner(
        arm_controller,
        namespace,
    )

    gripper_spawner = create_spawner(
        gripper_controller,
        namespace,
    )

    return {
        "state_publisher": state_publisher,
        "spawn_entity": spawn_entity,
        "jsb_spawner": jsb_spawner,
        "arm_spawner": arm_spawner,
        "gripper_spawner": gripper_spawner,
    }


def generate_launch_description():
    robot_share = get_package_share_directory(
        "ur5e_gripper_moveit_config"
    )

    warehouse_share = get_package_share_directory(
        "production_line_bringup"
    )

    layout_file = Path(
        warehouse_share
    ) / "config" / "warehouse_layout.yaml"

    with layout_file.open(
        "r",
        encoding="utf-8",
    ) as stream:
        layout = yaml.safe_load(stream)

    transport = layout["zones"]["transport"]["origin"]
    assembly = layout["zones"]["assembly"]["origin"]

    # Robot1位于运输区局部-X方向0.55m。
    robot1_x, robot1_y = local_to_world(
        transport,
        -0.55,
        0.0,
    )
    robot1_yaw = float(transport["yaw"])

    # Robot2位于装配区局部+Y方向，朝向装配中心。
    robot2_x, robot2_y = local_to_world(
        assembly,
        0.0,
        0.78,
    )
    robot2_yaw = (
        float(assembly["yaw"])
        - math.pi / 2.0
    )



    # 最终试摆确认的Robot2世界偏移。

    # 最终试摆确认的Robot2世界偏移。

    # DG_FINAL_CELL_LAYOUT_20260804
    # 最终试摆确认的Robot2世界偏移。
    robot2_x += 0.21628454327583313
    robot2_y += 0.4050235450267792

    # Robot3位于装配区局部-Y方向，朝向装配中心。
    robot3_x, robot3_y = local_to_world(
        assembly,
        0.0,
        -0.78,
    )
    robot3_yaw = (
        float(assembly["yaw"])
        + math.pi / 2.0
    )



    # 最终试摆确认的Robot3世界偏移。

    # 最终试摆确认的Robot3世界偏移。

    # 最终试摆确认的Robot3世界偏移。
    robot3_x += -0.20884574949741364
    robot3_y += 0.3011266887187958

    robot1 = create_robot(
        package_share=robot_share,
        namespace="robot1",
        entity_name="robot1_cell",
        ur_name="ur",
        prefix="",
        stand_name="robot1_stand",
        world_x=robot1_x,
        world_y=robot1_y,
        world_yaw=robot1_yaw,
        controllers_file="robot1_controllers.yaml",
        joint_state_broadcaster=(
            "robot1_joint_state_broadcaster"
        ),
        arm_controller="ur5e_arm_controller",
        gripper_controller="gripper_controller",
    )

    robot2 = create_robot(
        package_share=robot_share,
        namespace="robot2",
        entity_name="robot2_cell",
        ur_name="left_ur",
        prefix="left_",
        stand_name="robot2_stand",
        world_x=robot2_x,
        world_y=robot2_y,
        world_yaw=robot2_yaw,
        controllers_file="robot2_controllers.yaml",
        joint_state_broadcaster=(
            "robot2_joint_state_broadcaster"
        ),
        arm_controller=(
            "left_ur5e_arm_controller"
        ),
        gripper_controller=(
            "left_gripper_controller"
        ),
    )

    robot3 = create_robot(
        package_share=robot_share,
        namespace="robot3",
        entity_name="robot3_cell",
        ur_name="right_ur",
        prefix="right_",
        stand_name="robot3_stand",
        world_x=robot3_x,
        world_y=robot3_y,
        world_yaw=robot3_yaw,
        controllers_file="robot3_controllers.yaml",
        joint_state_broadcaster=(
            "robot3_joint_state_broadcaster"
        ),
        arm_controller=(
            "right_ur5e_arm_controller"
        ),
        gripper_controller=(
            "right_gripper_controller"
        ),
    )

    warehouse_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                warehouse_share,
                "launch",
                "warehouse_world.launch.py",
            )
        ),
        launch_arguments={
            "scene": LaunchConfiguration("scene"),
            "gui": LaunchConfiguration("gui"),
            "verbose": LaunchConfiguration(
                "verbose"
            ),
        }.items(),
    )

    # ========================================================
    # 完全串行启动：
    # Robot1实体 -> JSB -> 机械臂 -> 夹爪
    # Robot2实体 -> JSB -> 机械臂 -> 夹爪
    # Robot3实体 -> JSB -> 机械臂 -> 夹爪
    #
    # 避免三个Gazebo插件全部加载以后，
    # 最后一个ROS namespace影响前两台控制器节点。
    # ========================================================

    delayed_robot1_spawn = TimerAction(
        period=5.0,
        actions=[
            robot1["spawn_entity"],
        ],
    )

    start_robot1_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=robot1["spawn_entity"],
            on_exit=[
                robot1["jsb_spawner"],
            ],
        )
    )

    start_robot1_arm = RegisterEventHandler(
        OnProcessExit(
            target_action=robot1["jsb_spawner"],
            on_exit=[
                robot1["arm_spawner"],
            ],
        )
    )

    start_robot1_gripper = RegisterEventHandler(
        OnProcessExit(
            target_action=robot1["arm_spawner"],
            on_exit=[
                robot1["gripper_spawner"],
            ],
        )
    )

    spawn_robot2_after_robot1_ready = (
        RegisterEventHandler(
            OnProcessExit(
                target_action=robot1[
                    "gripper_spawner"
                ],
                on_exit=[
                    robot2["spawn_entity"],
                ],
            )
        )
    )

    start_robot2_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=robot2["spawn_entity"],
            on_exit=[
                robot2["jsb_spawner"],
            ],
        )
    )

    start_robot2_arm = RegisterEventHandler(
        OnProcessExit(
            target_action=robot2["jsb_spawner"],
            on_exit=[
                robot2["arm_spawner"],
            ],
        )
    )

    start_robot2_gripper = RegisterEventHandler(
        OnProcessExit(
            target_action=robot2["arm_spawner"],
            on_exit=[
                robot2["gripper_spawner"],
            ],
        )
    )

    spawn_robot3_after_robot2_ready = (
        RegisterEventHandler(
            OnProcessExit(
                target_action=robot2[
                    "gripper_spawner"
                ],
                on_exit=[
                    robot3["spawn_entity"],
                ],
            )
        )
    )

    start_robot3_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=robot3["spawn_entity"],
            on_exit=[
                robot3["jsb_spawner"],
            ],
        )
    )

    start_robot3_arm = RegisterEventHandler(
        OnProcessExit(
            target_action=robot3["jsb_spawner"],
            on_exit=[
                robot3["arm_spawner"],
            ],
        )
    )

    start_robot3_gripper = RegisterEventHandler(
        OnProcessExit(
            target_action=robot3["arm_spawner"],
            on_exit=[
                robot3["gripper_spawner"],
            ],
        )
    )

    layout_summary = LogInfo(
        msg=(
            "\n"
            "===== 三机械臂仓库布局 =====\n"
            f"Robot1: x={robot1_x:.6f}, "
            f"y={robot1_y:.6f}, "
            f"yaw={robot1_yaw:.6f}\n"
            f"Robot2: x={robot2_x:.6f}, "
            f"y={robot2_y:.6f}, "
            f"yaw={robot2_yaw:.6f}\n"
            f"Robot3: x={robot3_x:.6f}, "
            f"y={robot3_y:.6f}, "
            f"yaw={robot3_yaw:.6f}"
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scene",
                default_value="open",
                description=(
                    "仓库场景：open或demo"
                ),
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="是否启动Gazebo GUI",
            ),
            DeclareLaunchArgument(
                "verbose",
                default_value="true",
                description="是否显示Gazebo详细日志",
            ),

            layout_summary,
            warehouse_launch,

            robot1["state_publisher"],
            robot2["state_publisher"],
            robot3["state_publisher"],

            delayed_robot1_spawn,

            start_robot1_jsb,
            start_robot1_arm,
            start_robot1_gripper,
            spawn_robot2_after_robot1_ready,

            start_robot2_jsb,
            start_robot2_arm,
            start_robot2_gripper,
            spawn_robot3_after_robot2_ready,

            start_robot3_jsb,
            start_robot3_arm,
            start_robot3_gripper,
        ]
    )

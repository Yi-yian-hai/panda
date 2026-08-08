import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ur_moveit_config.launch_common import load_yaml


def local_to_world(origin, local_x, local_y):
    yaw = float(origin["yaw"])
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    world_x = float(origin["x"]) + cosine * local_x - sine * local_y
    world_y = float(origin["y"]) + sine * local_x + cosine * local_y
    return world_x, world_y


def launch_setup(_context):
    robot_share = get_package_share_directory("ur5e_gripper_moveit_config")
    warehouse_share = get_package_share_directory("production_line_bringup")

    layout_file = Path(warehouse_share) / "config" / "warehouse_layout.yaml"
    with layout_file.open("r", encoding="utf-8") as stream:
        layout = yaml.safe_load(stream)

    assembly = layout["zones"]["assembly"]["origin"]
    robot2_x, robot2_y = local_to_world(assembly, 0.0, 0.78)
    robot3_x, robot3_y = local_to_world(assembly, 0.0, -0.78)
    robot2_yaw = float(assembly["yaw"]) - math.pi / 2.0
    robot3_yaw = float(assembly["yaw"]) + math.pi / 2.0

    urdf_file = os.path.join(robot_share, "urdf", "robot2_robot3_moveit.urdf.xacro")
    srdf_file = os.path.join(robot_share, "srdf", "robot2_robot3_moveit.srdf.xacro")

    # DG_PERMANENT_CELL_OFFSETS_20260804


    # DG_FINAL_CELL_LAYOUT_20260804
    # 与Gazebo最终试摆位置保持一致。
    robot2_x += 0.21628454327583313
    robot2_y += 0.4050235450267792
    robot3_x += -0.20884574949741364
    robot3_y += 0.3011266887187958

    robot_description_content = Command([
        FindExecutable(name="xacro"), " ", urdf_file, " ",
        f"robot2_x:={robot2_x:.9f}", " ",
        f"robot2_y:={robot2_y:.9f}", " ",
        f"robot2_yaw:={robot2_yaw:.9f}", " ",
        f"robot3_x:={robot3_x:.9f}", " ",
        f"robot3_y:={robot3_y:.9f}", " ",
        f"robot3_yaw:={robot3_yaw:.9f}", " ",
        "sim_gazebo:=false",
    ])
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    semantic_content = Command([FindExecutable(name="xacro"), " ", srdf_file])
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(semantic_content, value_type=str)
    }

    kinematics_file = os.path.join(
        robot_share, "config", "robot2_robot3_kinematics.yaml"
    )

    ompl_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": "default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints",
            "start_state_max_bounds_error": 0.1,
        }
    }
    ompl_config["move_group"].update(load_yaml(
        "ur5e_gripper_moveit_config",
        "config/robot2_robot3_ompl_planning.yaml",
    ))

    controllers = load_yaml(
        "ur5e_gripper_moveit_config",
        "config/robot2_robot3_moveit_controllers.yaml",
    )
    controller_config = {
        "moveit_simple_controller_manager": controllers,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }

    execution_config = {
        "moveit_manage_controllers": False,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    scene_monitor = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "publish_robot_description": True,
        "publish_robot_description_semantic": True,
    }

    joint_state_filter = Node(
        package="ur5e_gripper_moveit_config",
        executable="robot2_robot3_joint_state_filter.py",
        name="robot2_robot3_joint_state_filter",
        output="screen",
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        remappings=[
            ("joint_states", "/robot2_robot3/joint_states"),
        ],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_file,
            ompl_config,
            controller_config,
            execution_config,
            scene_monitor,
            {"use_sim_time": True},
        ],
    )

    robot3_smoke = Node(
        package="ur5e_gripper_moveit_config",
        executable="robot3_moveit_smoke",
        name="robot3_moveit_smoke",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_robot3_smoke")),
        remappings=[
            ("joint_states", "/robot2_robot3/joint_states"),
        ],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_file,
            {"use_sim_time": True},
        ],
    )

    robot3_object_follower = Node(
        package="ur5e_gripper_moveit_config",
        executable="robot3_object_follower.py",
        name="robot3_object_follower",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_robot3_pick")),
        parameters=[{"use_sim_time": True}],
    )

    robot3_pick = Node(
        package="ur5e_gripper_moveit_config",
        executable="robot3_pick_mcb",
        name="robot3_pick_mcb",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_robot3_pick")),
        remappings=[("joint_states", "/robot2_robot3/joint_states")],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_file,
            {"use_sim_time": True},
        ],
    )

    return [
        joint_state_filter,
        move_group,
        robot3_smoke,
        robot3_object_follower,
        robot3_pick,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("run_robot3_pick", default_value="false"),
        DeclareLaunchArgument("run_robot3_smoke", default_value="false"),
        OpaqueFunction(function=launch_setup),
    ])

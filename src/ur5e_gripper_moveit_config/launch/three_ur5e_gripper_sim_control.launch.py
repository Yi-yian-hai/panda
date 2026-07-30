from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def create_spawner(controller_name: str) -> Node:
    """创建一个ros2_control控制器加载节点。"""

    return Node(
        package="controller_manager",
        executable="spawner",
        name=f"spawn_{controller_name}",
        output="screen",
        arguments=[
            controller_name,
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "120",
        ],
    )


def generate_launch_description():

    package_share = FindPackageShare(
        "ur5e_gripper_moveit_config"
    )

    # 三机械臂总Xacro
    xacro_file = PathJoinSubstitution(
        [
            package_share,
            "urdf",
            "three_ur5e_gripper.urdf.xacro",
        ]
    )

    # 继续使用你当前的Gazebo产线环境
    world_file = PathJoinSubstitution(
        [
            package_share,
            "gazebo",
            "sim_env.world",
        ]
    )

    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            xacro_file,
        ]
    )

    robot_description = {
        "robot_description": robot_description_content
    }

    # 发布三台机械臂的TF
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": True},
        ],
    )

    # 启动唯一的Gazebo世界
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("gazebo_ros"),
                    "launch",
                    "gazebo.launch.py",
                ]
            )
        ),
        launch_arguments={
            "world": world_file,
            "verbose": "true",
        }.items(),
    )

    # 将三台机械臂作为一个整体生成到Gazebo
    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_three_ur5e",
        output="screen",
        arguments=[
            "-entity",
            "three_ur5e_gripper",
            "-topic",
            "robot_description",
            "-timeout",
            "120",
        ],
    )

    # 等待Gazebo世界完全加载后，再生成大型三机械臂模型
    delayed_spawn_robot = TimerAction(
        period=5.0,
        actions=[spawn_robot],
    )

    # 关节状态发布器
    joint_state_broadcaster = create_spawner(
        "joint_state_broadcaster"
    )

    # 三个机械臂控制器
    ur5e_arm_controller = create_spawner(
        "ur5e_arm_controller"
    )

    left_ur5e_arm_controller = create_spawner(
        "left_ur5e_arm_controller"
    )

    right_ur5e_arm_controller = create_spawner(
        "right_ur5e_arm_controller"
    )

    # 三个夹爪控制器
    gripper_controller = create_spawner(
        "gripper_controller"
    )

    left_gripper_controller = create_spawner(
        "left_gripper_controller"
    )

    right_gripper_controller = create_spawner(
        "right_gripper_controller"
    )

    # 模型生成完成后，加载joint_state_broadcaster
    start_joint_state_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[
                joint_state_broadcaster,
            ],
        )
    )

    # joint_state_broadcaster成功后加载六个运动控制器
    start_controllers_after_joint_state = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[
                ur5e_arm_controller,
                gripper_controller,
                left_ur5e_arm_controller,
                left_gripper_controller,
                right_ur5e_arm_controller,
                right_gripper_controller,
            ],
        )
    )

    return LaunchDescription(
        [
            robot_state_publisher,
            gazebo,
            delayed_spawn_robot,
            start_joint_state_after_spawn,
            start_controllers_after_joint_state,
        ]
    )

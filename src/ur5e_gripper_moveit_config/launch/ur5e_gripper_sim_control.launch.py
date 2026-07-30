# LaunchDescription：
# 用于保存整个 launch 文件要启动的动作和节点
from launch import LaunchDescription


# DeclareLaunchArgument：
# 声明可以从命令行传入的启动参数
#
# IncludeLaunchDescription：
# 在当前 launch 文件中包含另一个 launch 文件
#
# OpaqueFunction：
# 让 launch 系统在运行时调用普通 Python 函数
#
# RegisterEventHandler：
# 注册事件处理器，例如“某个进程退出后启动另一个节点”
#
# ExecuteProcess：
# 直接执行终端命令
# 注意：当前代码没有实际使用 ExecuteProcess
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    ExecuteProcess
)


# IfCondition：
# 当条件为 true 时启动节点
#
# UnlessCondition：
# 当条件为 false 时启动节点
# 注意：当前代码没有使用 UnlessCondition
from launch.conditions import IfCondition, UnlessCondition


# OnProcessExit：
# 当指定进程退出后执行后续动作
from launch.event_handlers import OnProcessExit


# PythonLaunchDescriptionSource：
# 指定要包含的 Python launch 文件
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)


# Command：
# 执行一条命令并取得输出，这里用于运行 xacro
#
# FindExecutable：
# 查找系统中的可执行程序，例如 xacro
#
# LaunchConfiguration：
# 获取 DeclareLaunchArgument 声明的启动参数
#
# PathJoinSubstitution：
# 在 launch 系统中拼接文件路径
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution
)


# ROS 2 节点启动动作
from launch_ros.actions import Node


# 查找已经安装的 ROS 2 功能包 share 目录
from launch_ros.substitutions import FindPackageShare


# 普通 Python 方式查找 ROS 2 包的 share 目录
# 注意：当前代码没有使用 get_package_share_directory
from ament_index_python.packages import (
    get_package_share_directory
)


# Python 标准库，用于处理文件路径
import os


def launch_setup(context, *args, **kwargs):
    """
    真正创建各个节点和启动动作的函数。

    OpaqueFunction 会在 launch 运行时调用这个函数。

    context：
        当前 launch 的运行上下文，
        LaunchConfiguration 会通过它取得参数值。

    *args、**kwargs：
        用于接收额外的位置参数和关键字参数。
        当前函数中没有实际使用。
    """

    # ============================================================
    # 1. 读取通用启动参数
    # ============================================================

    # 获取 description_package 参数
    #
    # 默认值：
    # ur5e_gripper_moveit_config
    #
    # 表示机器人 URDF/Xacro 放在哪个 ROS 2 功能包中
    description_package = LaunchConfiguration(
        "description_package"
    )


    # 获取 description_file 参数
    #
    # 默认值：
    # ur5e_gripper.urdf.xacro
    #
    # 表示具体使用哪个机器人描述文件
    description_file = LaunchConfiguration(
        "description_file"
    )


    # 获取 launch_rviz 参数
    #
    # true：
    # 启动 RViz
    #
    # false：
    # 不启动 RViz
    launch_rviz = LaunchConfiguration(
        "launch_rviz"
    )


    # ============================================================
    # 2. 找到 Gazebo 世界文件
    # ============================================================

    # FindPackageShare(...).find(...) 会找到：
    #
    # /root/ros2_ws/ur5e_grasp_ws/
    # install/ur5e_gripper_moveit_config/
    # share/ur5e_gripper_moveit_config
    #
    # 然后拼接：
    #
    # gazebo/sim_env.world
    gazebo_world_file = os.path.join(
        FindPackageShare(
            package="ur5e_gripper_moveit_config"
        ).find(
            "ur5e_gripper_moveit_config"
        ),
        "gazebo",
        "sim_env.world"
    )

    # 最终大致对应：
    #
    # /root/ros2_ws/ur5e_grasp_ws/
    # install/ur5e_gripper_moveit_config/
    # share/ur5e_gripper_moveit_config/
    # gazebo/sim_env.world
    #
    # 这个 world 文件中包含：
    # - 地面
    # - 桌子
    # - 方块
    # - 墙壁
    # - 光源
    #
    # 你要修改桌子坐标，改的就是 sim_env.world。


    # ============================================================
    # 3. 找到 RViz 配置文件
    # ============================================================

    # 拼接 RViz 配置文件路径：
    #
    # <description_package>/rviz/view_robot.rviz
    rviz_config_file = PathJoinSubstitution(
        [
            FindPackageShare(description_package),
            "rviz",
            "view_robot.rviz"
        ]
    )


    # ============================================================
    # 4. 运行 Xacro，生成 robot_description
    # ============================================================

    # Command 会执行类似下面的命令：
    #
    # xacro \
    # /.../ur5e_gripper_moveit_config/
    # urdf/ur5e_gripper.urdf.xacro
    #
    # 执行结果是一整段 URDF XML 字符串。
    robot_description_content = Command(
        [
            # 查找 xacro 可执行程序
            PathJoinSubstitution(
                [
                    FindExecutable(name="xacro")
                ]
            ),

            # 命令中的空格
            " ",

            # 机器人 Xacro 文件路径
            PathJoinSubstitution(
                [
                    FindPackageShare(
                        description_package
                    ),
                    "urdf",
                    description_file
                ]
            ),
        ]
    )


    # 把生成的 URDF XML 放入：
    #
    # robot_description 参数
    #
    # robot_state_publisher 和 Gazebo 都会使用这个参数。
    robot_description = {
        "robot_description":
            robot_description_content
    }


    # ============================================================
    # 5. 启动 robot_state_publisher
    # ============================================================

    robot_state_publisher_node = Node(
        # 节点所在功能包
        package="robot_state_publisher",

        # 节点可执行程序
        executable="robot_state_publisher",

        # 标准输出和错误输出都显示出来
        output="both",

        # 给节点传入参数
        parameters=[
            # 使用 Gazebo 仿真时间
            {
                "use_sim_time": True
            },

            # 机器人完整 URDF
            robot_description
        ],
    )

    # robot_state_publisher 的主要作用：
    #
    # joint_states + URDF
    #       ↓
    # 计算机器人各 link 的 TF
    #       ↓
    # 发布 /tf 和 /tf_static


    # ============================================================
    # 6. 定义 RViz 节点
    # ============================================================

    rviz_node = Node(
        # RViz功能包
        package="rviz2",

        # RViz可执行程序
        executable="rviz2",

        # 节点名称
        name="rviz2",

        # 将输出写入ROS日志
        output="log",

        # 启动RViz时加载指定配置文件
        #
        # 等价于终端命令：
        # rviz2 -d view_robot.rviz
        arguments=[
            "-d",
            rviz_config_file
        ],

        # 只有 launch_rviz 为 true 时才启动
        condition=IfCondition(
            launch_rviz
        ),
    )


    # ============================================================
    # 7. 启动 joint_state_broadcaster
    # ============================================================

    joint_state_broadcaster_spawner = Node(
        # 控制器管理功能包
        package="controller_manager",

        # spawner用于加载和激活控制器
        executable="spawner",

        # 等价于：
        #
        # ros2 run controller_manager spawner \
        # joint_state_broadcaster \
        # --controller-manager /controller_manager
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager"
        ],
    )

    # joint_state_broadcaster负责发布：
    #
    # /joint_states
    #
    # 内容包括：
    # - 关节名称
    # - 关节位置
    # - 关节速度
    # - 关节力矩


    # ============================================================
    # 8. joint_state_broadcaster加载完成后再启动RViz
    # ============================================================

    delay_rviz_after_joint_state_broadcaster_spawner = (
        RegisterEventHandler(
            event_handler=OnProcessExit(
                # 监听这个spawner进程
                target_action=
                    joint_state_broadcaster_spawner,

                # spawner退出后启动RViz
                on_exit=[
                    rviz_node
                ],
            )
        )
    )

    # spawner在成功加载控制器后会结束，
    # 所以这里的逻辑是：
    #
    # joint_state_broadcaster加载完成
    #             ↓
    # spawner进程退出
    #             ↓
    # 启动RViz
    #
    # 这样可以避免RViz刚启动时还没有/joint_states。


    # ============================================================
    # 9. 启动UR5e机械臂轨迹控制器
    # ============================================================

    ur5e_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",

        # 等价于：
        #
        # ros2 run controller_manager spawner \
        # ur5e_arm_controller \
        # -c /controller_manager
        arguments=[
            "ur5e_arm_controller",
            "-c",
            "/controller_manager"
        ],
    )

    # 这个控制器的具体配置来自：
    #
    # ur5e_gripper_moveit_config/
    # config/ur5e_gripper_controllers.yaml
    #
    # 它通常控制：
    #
    # shoulder_pan_joint
    # shoulder_lift_joint
    # elbow_joint
    # wrist_1_joint
    # wrist_2_joint
    # wrist_3_joint
    #
    # 并提供：
    #
    # /ur5e_arm_controller/
    # follow_joint_trajectory


    # ============================================================
    # 10. 启动Robotiq夹爪控制器
    # ============================================================

    robotiq_gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",

        # 等价于：
        #
        # ros2 run controller_manager spawner \
        # gripper_controller \
        # -c /controller_manager
        arguments=[
            "gripper_controller",
            "-c",
            "/controller_manager"
        ],
    )

    # 它通常提供Action：
    #
    # /gripper_controller/gripper_cmd
    #
    # C++代码中的：
    #
    # node->grasp(0.36)
    #
    # 最终就是把目标发送到这个控制器。


    # ============================================================
    # 11. 启动 Gazebo
    # ============================================================

    gazebo = IncludeLaunchDescription(
        # 包含gazebo_ros官方启动文件：
        #
        # gazebo_ros/launch/gazebo.launch.py
        PythonLaunchDescriptionSource(
            [
                FindPackageShare(
                    "gazebo_ros"
                ),
                "/launch",
                "/gazebo.launch.py"
            ]
        ),

        # 向Gazebo启动文件传入world参数
        launch_arguments={
            "world": gazebo_world_file,
        }.items(),
    )

    # Gazebo启动时会加载：
    #
    # sim_env.world
    #
    # 所以桌子、墙壁、方块和光源都是在这里进入Gazebo的。


    # ============================================================
    # 12. 将机器人模型生成到Gazebo
    # ============================================================

    gazebo_spawn_robot = Node(
        package="gazebo_ros",

        # spawn_entity.py负责向Gazebo添加模型
        executable="spawn_entity.py",

        # 当前ROS节点名称
        name="spawn_ur",

        arguments=[
            # Gazebo中的模型名称
            "-entity",
            "ur5e_gripper",

            # 从哪个ROS话题读取机器人描述
            "-topic",
            "robot_description"
        ],

        # 在终端显示输出
        output="screen",
    )

    # 它会读取：
    #
    # /robot_description
    #
    # 然后把URDF转换并生成到Gazebo中。
    #
    # Gazebo中的模型名称为：
    #
    # ur5e_gripper


    # ============================================================
    # 13. 汇总所有需要启动的节点和动作
    # ============================================================

    nodes_to_start = [
        # 发布机器人TF
        robot_state_publisher_node,

        # 加载关节状态广播器
        joint_state_broadcaster_spawner,

        # joint_state_broadcaster结束后启动RViz
        delay_rviz_after_joint_state_broadcaster_spawner,

        # 加载机械臂控制器
        ur5e_arm_controller_spawner,

        # 加载夹爪控制器
        robotiq_gripper_controller_spawner,

        # 启动Gazebo并加载world
        gazebo,

        # 把UR5e生成到Gazebo中
        gazebo_spawn_robot,
    ]


    # 把所有启动动作返回给launch系统
    return nodes_to_start


def generate_launch_description():
    """
    ROS 2 launch 文件的固定入口函数。

    ros2 launch 执行该文件时，
    会调用 generate_launch_description()。
    """

    # 保存所有声明的启动参数
    declared_arguments = []


    # ============================================================
    # 1. 声明 description_package 参数
    # ============================================================

    declared_arguments.append(
        DeclareLaunchArgument(
            "description_package",

            # 默认机器人描述包
            default_value=
                "ur5e_gripper_moveit_config",

            description=(
                "Description package with robot "
                "URDF/XACRO files. Usually the "
                "argument is not set, it enables "
                "use of a custom description."
            ),
        )
    )

    # 启动时可以覆盖：
    #
    # ros2 launch 包名 文件名 \
    # description_package:=其他描述包


    # ============================================================
    # 2. 声明 description_file 参数
    # ============================================================

    declared_arguments.append(
        DeclareLaunchArgument(
            "description_file",

            # 默认机器人总装Xacro
            default_value=
                "ur5e_gripper.urdf.xacro",

            description=(
                "URDF/XACRO description file "
                "with the robot."
            ),
        )
    )

    # 可以这样替换：
    #
    # description_file:=other_robot.urdf.xacro


    # ============================================================
    # 3. 声明prefix参数
    # ============================================================

    declared_arguments.append(
        DeclareLaunchArgument(
            "prefix",

            # 默认不使用关节前缀
            default_value='""',

            description=(
                "Prefix of the joint names, "
                "useful for multi-robot setup. "
                "If changed then joint names "
                "in controller configuration "
                "also have to be updated."
            ),
        )
    )

    # prefix原本是为了多机械臂使用，例如：
    #
    # prefix:=robot1_
    # prefix:=robot2_
    #
    # 但是注意：
    #
    # 当前代码只是声明了prefix，
    # 并没有将prefix传给xacro命令。
    #
    # 因此目前执行：
    #
    # prefix:=robot1_
    #
    # 实际上不会修改机器人关节名称。


    # ============================================================
    # 4. 声明start_joint_controller参数
    # ============================================================

    declared_arguments.append(
        DeclareLaunchArgument(
            "start_joint_controller",

            # 默认启动控制器
            default_value="true",

            description=(
                "Enable headless mode "
                "for robot control"
            ),
        )
    )

    # 注意：
    #
    # 当前代码虽然声明了这个参数，
    # 但没有在控制器spawner中添加IfCondition。
    #
    # 所以即使传：
    #
    # start_joint_controller:=false
    #
    # 控制器仍然会启动。


    # ============================================================
    # 5. 声明initial_joint_controller参数
    # ============================================================

    declared_arguments.append(
        DeclareLaunchArgument(
            "initial_joint_controller",

            # 默认机械臂控制器名称
            default_value=
                "ur5e_arm_controller",

            description=(
                "Robot controller to start."
            ),
        )
    )

    # 注意：
    #
    # 当前ur5e_arm_controller_spawner仍然写死为：
    #
    # "ur5e_arm_controller"
    #
    # 没有使用LaunchConfiguration(
    #     "initial_joint_controller"
    # )
    #
    # 所以这个参数目前也没有实际作用。


    # ============================================================
    # 6. 声明launch_rviz参数
    # ============================================================

    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_rviz",

            # 默认不启动RViz
            default_value="False",

            description="Launch RViz?"
        )
    )

    # 启动RViz时可以执行：
    #
    # ros2 launch ... \
    # launch_rviz:=true


    # ============================================================
    # 7. 返回整个LaunchDescription
    # ============================================================

    return LaunchDescription(
        # 先声明所有参数
        declared_arguments

        +

        # 然后在运行时调用launch_setup()
        [
            OpaqueFunction(
                function=launch_setup
            )
        ]
    )
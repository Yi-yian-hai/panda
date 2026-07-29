# from launch import LaunchDescription
# from launch_ros.actions import Node
# from launch.actions import ExecuteProcess

# def generate_launch_description():
#     return LaunchDescription([
#         # 启动 octomap_server_node
#         Node(
#             package='octomap_server',
#             executable='octomap_server_node',
#             name='octomap_server',
#             output='screen',
#             parameters=[
#                 {
#                     'frame_id': 'camera_depth_optical_frame',
#                     'base_frame_id': 'base_link',  # 输出 OctoMap 的坐标系
#                     'sensor_model': 'beam',
#                     'resolution': 0.02,
#                     'max_range': 5.0,
#                     'color': False
#                 }
#             ],
#             remappings=[
#                 ('/cloud_in', '/depth/points')
#             ]
#         ),
        
#         # 启动 ur5e_octomap_moveit 的 octo_map_to_planning_scene_node
#         # ExecuteProcess(
#         #     cmd=['ros2', 'run', 'ur5e_octomap_moveit', 'octo_map_to_planning_scene_node'],
#         #     output='screen'
#         # )
#     ])


# ROS 2 Launch 系统中的“启动描述”类。
# generate_launch_description() 最终需要返回一个 LaunchDescription 对象。
from launch import LaunchDescription

# ROS 2 专用的 Node 启动动作。
# 用于启动一个 ROS 2 节点，相当于执行：
# ros2 run <package> <executable>
from launch_ros.actions import Node

# 通用进程启动动作。
# 可以启动任意系统命令，例如 ros2 run、Python 脚本、Shell 命令等。
# 当前代码中对应部分被注释，因此这个导入暂时没有实际作用。
from launch.actions import ExecuteProcess


def generate_launch_description():
    """
    ROS 2 Python Launch 文件的标准入口函数。

    ros2 launch 启动此文件时，会自动查找并调用这个函数。

    返回值：
        LaunchDescription：
            包含所有需要启动的节点、进程和其他 Launch 动作。
    """

    return LaunchDescription([

        # ============================================================
        # 启动 octomap_server_node
        # ============================================================
        #
        # 主要数据流：
        #
        # /depth/points
        #       ↓
        # octomap_server_node
        #       ↓
        # octomap_binary
        # octomap_full
        # occupied_cells_vis_array
        # octomap_point_cloud_centers
        # projected_map
        #
        Node(
            # ROS 2 软件包名称。
            #
            # ROS 2 会在已经 source 的环境中查找：
            # share/octomap_server
            package='octomap_server',

            # 软件包中的可执行程序名称。
            #
            # 等价命令：
            # ros2 run octomap_server octomap_server_node
            executable='octomap_server_node',

            # 启动后显示在 ROS 2 节点图中的节点名称。
            #
            # 可以通过以下命令查看：
            # ros2 node list
            #
            # 预计显示：
            # /octomap_server
            name='octomap_server',

            # 将节点的标准输出和错误输出显示在当前终端。
            #
            # 如果不设置为 screen，一部分日志可能写入 ROS 日志目录，
            # 而不会直接显示在启动终端中。
            output='screen',

            # 向 octomap_server_node 传递 ROS 2 参数。
            #
            # parameters 是一个列表，可以放入：
            # 1. Python 字典
            # 2. YAML 参数文件路径
            parameters=[
                {
                    # ------------------------------------------------
                    # OctoMap 固定坐标系
                    # ------------------------------------------------
                    #
                    # OctoMap 最终使用的全局坐标系，也可以理解为：
                    # 点云转换后的目标坐标系；
                    # OctoMap 输出消息使用的坐标系；
                    # 三维地图固定所在的坐标系。
                    #
                    # 对 UR5e + MoveIt，通常建议使用：
                    # base_link、world 或其他固定世界坐标系。
                    #
                    # 前提是 TF 树中必须存在：
                    #
                    # base_link
                    #     ↓
                    # camera_depth_optical_frame
                    #
                    # 即 octomap_server 能够把相机点云转换到 base_link。
                    'frame_id': 'base_link',

                    # ------------------------------------------------
                    # 机器人基座坐标系
                    # ------------------------------------------------
                    #
                    # 这个参数不是 OctoMap 的输出坐标系。
                    #
                    # 它主要用于启用地面平面过滤时：
                    # octomap_server 会先把点云转换到 base_frame_id，
                    # 然后检测水平地面，再转换到 frame_id。
                    #
                    # 当前没有开启 filter_ground_plane，
                    # 因此这个参数通常不会参与地面分割。
                    'base_frame_id': 'base_link',

                    # ------------------------------------------------
                    # OctoMap 体素分辨率，单位：米
                    # ------------------------------------------------
                    #
                    # 0.02 表示每个最小体素边长为 0.02 米，也就是 2 cm。
                    #
                    # 数值越小：
                    #   地图越精细；
                    #   内存占用越大；
                    #   点云处理速度越慢；
                    #   MoveIt 碰撞检测负担越重。
                    #
                    # 数值越大：
                    #   地图越粗糙；
                    #   内存占用越小；
                    #   更新速度越快。
                    #
                    # UR5e 抓取环境常见起点：
                    # 0.02～0.05 米。
                    'resolution': 0.02,

                    # ------------------------------------------------
                    # 传感器最大有效距离，单位：米
                    # ------------------------------------------------
                    #
                    # 正确参数名称是：
                    # sensor_model.max_range
                    #
                    # 点云中距离相机原点超过 5 米的点，
                    # 不会被直接标记为超过范围处的占据终点。
                    #
                    # 对超出范围的光线，OctoMap 会将光线截断到最大距离，
                    # 并将截断范围内经过的区域更新为空闲空间。
                    #
                    # 设置为 -1.0 表示不限制最大距离。
                    'sensor_model.max_range': 5.0,

                    # ------------------------------------------------
                    # 是否使用彩色 OctoMap
                    # ------------------------------------------------
                    #
                    # 普通 octomap_server_node 主要生成占据信息。
                    #
                    # 如果需要将 RGB 颜色写入 OctoMap，
                    # 通常需要启动：
                    #
                    # color_octomap_server_node
                    #
                    # 并保证输入 PointCloud2 中包含 RGB 字段。
                    'colored_map': False,

                    # ------------------------------------------------
                    # 是否过滤孤立体素
                    # ------------------------------------------------
                    #
                    # 孤立体素通常来自深度相机噪声。
                    # 开启后可以过滤周围没有相邻占据体素的离散点。
                    #
                    # 优点：减少悬浮噪点。
                    # 缺点：非常小的真实物体也可能被过滤。
                    'filter_speckles': True,

                    # ------------------------------------------------
                    # 是否启用地面平面过滤
                    # ------------------------------------------------
                    #
                    # ROS 2 中正确参数名称是 filter_ground_plane，
                    # 不是 ROS 1 教程中常见的 filter_ground。
                    #
                    # False：
                    #   所有有效点均作为普通非地面点处理。
                    #
                    # True：
                    #   octomap_server 使用平面分割检测地面；
                    #   地面点只用于清除自由空间，不作为障碍物终点。
                    #
                    # 在机械臂桌面抓取场景中，不一定需要开启。
                    # 否则桌面有可能被错误识别为“地面”而被过滤。
                    'filter_ground_plane': False,

                    # ------------------------------------------------
                    # OctoMap 概率传感器模型
                    # ------------------------------------------------
                    #
                    # 一次点云命中某个体素时，该体素成为占据状态的概率参数。
                    # 官方默认值就是 0.7。
                    'sensor_model.hit': 0.7,

                    # 一条测量光线经过某个体素但没有在此终止时，
                    # 该体素成为空闲状态的概率参数。
                    # 官方默认值为 0.4。
                    'sensor_model.miss': 0.4,

                    # OctoMap 占据概率的最小截断值。
                    # 防止某个体素因为多次未命中而无限趋近于 0。
                    'sensor_model.min': 0.12,

                    # OctoMap 占据概率的最大截断值。
                    # 防止某个体素因为多次命中而无限趋近于 1。
                    'sensor_model.max': 0.97,

                    # ------------------------------------------------
                    # 是否压缩八叉树
                    # ------------------------------------------------
                    #
                    # 如果同一个父节点下的八个子体素状态完全相同，
                    # 可以合并为一个更高层级的节点。
                    #
                    # 这是无损压缩，可以减少内存占用。
                    'compress_map': True,

                    # ------------------------------------------------
                    # 点云高度过滤范围
                    # ------------------------------------------------
                    #
                    # 点云转换到 frame_id 后，只保留此 Z 高度范围内的点。
                    #
                    # 具体数值要根据机器人、桌面和相机位置调整。
                    #
                    # 当前使用宽范围，基本不主动裁剪点云。
                    'point_cloud_min_z': -2.0,
                    'point_cloud_max_z': 5.0,

                    # ------------------------------------------------
                    # 是否使用 transient local 类型话题
                    # ------------------------------------------------
                    #
                    # True：
                    #   新启动的 RViz 或订阅节点仍可以收到最近一次地图。
                    #
                    # 类似 ROS 1 中的 latched topic。
                    'latch': True,
                }
            ],

            # ROS 2 话题重映射。
            remappings=[
                (
                    # octomap_server_node 默认订阅的话题名称。
                    'cloud_in',

                    # 实际深度相机发布的点云话题。
                    #
                    # 消息类型必须是：
                    # sensor_msgs/msg/PointCloud2
                    '/depth/points'
                )
            ]
        ),

        # ============================================================
        # 将 OctoMap 添加到 MoveIt PlanningScene 的转换节点
        # ============================================================
        #
        # 当前整段被 # 注释，所以不会启动。
        #
        # 如果取消注释，实际执行的命令是：
        #
        # ros2 run ur5e_octomap_moveit \
        #     octo_map_to_planning_scene_node
        #
        # 这个自定义节点通常负责：
        #
        # octomap_server 发布 OctoMap
        #            ↓
        # octo_map_to_planning_scene_node
        #            ↓
        # MoveIt PlanningScene
        #            ↓
        # 机械臂规划时进行三维环境碰撞检测
        #
        # ExecuteProcess(
        #     # cmd 是要执行的完整命令，每个字符串对应一个命令行参数。
        #     cmd=[
        #         'ros2',
        #         'run',
        #         'ur5e_octomap_moveit',
        #         'octo_map_to_planning_scene_node'
        #     ],
        #
        #     # 将该进程的输出显示到当前终端。
        #     output='screen'
        # )
    ])
// 引入自己编写的 UR5e + Robotiq 夹爪控制类
// 里面声明了 plan_and_execute()、grasp()、get_cube_pose() 等函数
#include "ur5e_gripper_control/ur5e_gripper.h"

// TF2 缓冲区，用来保存各坐标系之间的变换关系
#include <tf2_ros/buffer.h>

// TF2 监听器，用来接收 /tf 和 /tf_static 中的坐标变换
#include <tf2_ros/transform_listener.h>

// 建议显式引入下面这些标准库，避免依赖其他头文件间接包含
#include <algorithm>  // std::min
#include <chrono>     // std::chrono::seconds
#include <cmath>      // M_PI
#include <memory>     // std::make_shared
#include <string>     // std::string
#include <thread>     // std::thread
#include <vector>     // std::vector

int main(int argc, char** argv) {
  // 初始化 ROS 2
  // argc、argv 用于接收命令行传入的 ROS 参数和重映射规则
  rclcpp::init(argc, argv);

  // 创建节点配置对象
  rclcpp::NodeOptions node_options;

  /*
   * 自动声明由 launch 文件或参数文件传入的参数。
   *
   * 例如 launch 文件传入：
   * target_pose_list
   * use_sim_time
   *
   * 即使没有在 C++ 代码中逐个 declare_parameter()，
   * 也允许节点读取这些参数。
   */
  node_options.automatically_declare_parameters_from_overrides(true);

  /*
   * 创建 UR5eGripper 节点。
   *
   * UR5eGripper 是你自己封装的控制类，
   * 通常继承自 rclcpp::Node。
   */
  auto node = std::make_shared<UR5eGripper>(node_options);

  /*
   * 初始化机械臂控制接口。
   *
   * 一般会在 init() 中创建：
   * MoveGroupInterface
   * 夹爪 Action 客户端
   * 运动规划相关对象
   */
  node->init();

  /*
   * 创建单线程执行器。
   *
   * 执行器负责处理：
   * - TF 数据回调
   * - Action 通信
   * - MoveIt 状态更新
   * - ROS 2 参数与服务
   */
  rclcpp::executors::SingleThreadedExecutor executor;

  // 把 UR5eGripper 节点加入执行器
  executor.add_node(node);

  /*
   * 开启一个单独线程运行 executor.spin()。
   *
   * 主线程继续执行机械臂抓取流程；
   * 后台线程持续处理 ROS 2 回调。
   *
   * detach() 表示线程与当前线程分离，
   * 后面不再通过 join() 等待它结束。
   */
  std::thread([&executor]() { executor.spin(); }).detach();

  /*
   * 保存所有放置目标位姿。
   *
   * 内部形式类似：
   *
   * {
   *   {x1, y1, z1, roll1, pitch1, yaw1},
   *   {x2, y2, z2, roll2, pitch2, yaw2}
   * }
   */
  std::vector<std::vector<double>> target_pose_list;

  /*
   * 从参数文件中读取放置位姿。
   *
   * 通常来自：
   * ur5e_gripper_control/config/target_pose_list.yaml
   */
  node->get_target_pose_list(target_pose_list);

  /*
   * TF 查询的参考坐标系。
   *
   * 后面要查询：
   * base_link 到 cube1
   * base_link 到 cube2
   * ...
   *
   * 从而得到方块在机械臂底座坐标系中的位置。
   */
  std::string from_frame = "base_link";

  /*
   * 要抓取的目标坐标系名称。
   *
   * cube1～cube6 通常由视觉节点 det_tf.py 发布。
   */
  std::vector<std::string> to_frame_list = {"cube1", "cube2", "cube3",
                                            "cube4", "cube5", "cube6"};

  /*
   * 保存成功获取到的所有方块抓取位姿。
   *
   * 每个方块位姿的格式：
   * {x, y, z, roll, pitch, yaw}
   */
  std::vector<std::vector<double>> cube_pose_list;

  /*
   * 遍历 cube1～cube6，
   * 依次获取它们相对于 base_link 的位姿。
   */
  for (size_t i = 0; i < to_frame_list.size(); i++) {
    // 保存当前一个方块的位姿
    std::vector<double> cube_pose;

    /*
     * 查询 TF：
     *
     * base_link → cube_i
     *
     * 查询成功后，cube_pose 通常得到：
     * {x, y, z, 0, 0, 0}
     */
    node->get_cube_pose(from_frame, to_frame_list[i], cube_pose);

    /*
     * 如果 cube_pose 为空，
     * 说明没有查询到对应方块的 TF。
     *
     * 可能原因：
     * - YOLO 没检测到该方块
     * - det_tf.py 没有发布该坐标系
     * - TF 尚未建立完成
     * - 坐标系名称不一致
     */
    if (cube_pose.empty()) {
      RCLCPP_WARN(rclcpp::get_logger("demo4"),
                  "Failed to get pose for %s, skipping",
                  to_frame_list[i].c_str());

      // 跳过当前方块，继续处理下一个
      continue;
    }

    /*
     * 对视觉检测得到的位置进行人工补偿。
     *
     * cube_pose[0]：X 坐标
     * 减少 0.012 m，即向 X 负方向移动 1.2 cm。
     */
    cube_pose[0] -= 0.012;

    /*
     * cube_pose[1]：Y 坐标
     * 增加 0.01 m，即向 Y 正方向移动 1 cm。
     */
    cube_pose[1] += 0.01;

    /*
     * cube_pose[2]：Z 坐标
     * 增加 0.14 m，即在方块位置上方 14 cm。
     *
     * 这更像“预抓取高度”。
     *
     * 注意：
     * 如果只运动到方块上方 14 cm 就闭合夹爪，
     * 夹爪可能实际上没有接触到方块。
     */
    cube_pose[2] += 0.14;

    /*
     * 设置末端执行器的姿态。
     *
     * cube_pose[3]：roll
     * cube_pose[4]：pitch
     * cube_pose[5]：yaw
     */
    cube_pose[3] = 0.0;

    // pitch = π，通常表示夹爪翻转朝下
    cube_pose[4] = M_PI;

    cube_pose[5] = 0.0;

    /*
     * 打印补偿后的抓取位置。
     *
     * 日志名称使用 demo4。
     */
    RCLCPP_INFO(rclcpp::get_logger("demo4"),
                "Adjusted cube pose for %s: x=%f, y=%f, z=%f",
                to_frame_list[i].c_str(), cube_pose[0], cube_pose[1],
                cube_pose[2]);

    // 把当前方块位姿存入抓取位姿列表
    cube_pose_list.push_back(cube_pose);
  }

  /*
   * 开始执行抓取和放置。
   *
   * std::min<size_t>(6, cube_pose_list.size())
   * 表示：
   * - 最多处理 6 个方块
   * - 如果实际只检测到 3 个，就只处理 3 个
   */
  for (size_t i = 0; i < std::min<size_t>(6, cube_pose_list.size()); i++) {
    /*
     * 规划并执行机械臂运动。
     *
     * plan_and_execute() 内部通常会：
     * 1. 把末端位姿转换成关节角
     * 2. 调用 MoveIt 规划
     * 3. 执行规划轨迹
     */
    bool grasp_success = node->plan_and_execute(cube_pose_list[i]);

    /*
     * 如果运动规划或执行失败，
     * 跳过当前方块，继续处理下一个。
     */
    if (!grasp_success) {
      continue;
    }

    /*
     * 控制夹爪闭合。
     *
     * 0.36 是夹爪目标位置，
     * 具体对应多大开口需要结合夹爪模型确认。
     */
    node->grasp(0.36);

    /*
     * 固定等待 1 秒，
     * 给夹爪留出闭合时间。
     *
     * 目前只是按时间等待，
     * 并没有真正判断夹爪 Action 是否执行完成。
     */
    rclcpp::sleep_for(std::chrono::seconds(1));

    /*
     * 检查是否存在与当前方块对应的放置位姿。
     *
     * 防止访问 target_pose_list 范围之外的数据。
     */
    if (i < target_pose_list.size()) {
      /*
       * 携带方块运动到第 i 个放置位置。
       */
      bool place_success = node->plan_and_execute(target_pose_list[i]);

      /*
       * 只有机械臂成功到达放置位置后，
       * 才打开夹爪释放方块。
       */
      if (place_success) {
        // 夹爪打开到位置 0
        node->grasp(0);

        // 等待夹爪打开
        rclcpp::sleep_for(std::chrono::seconds(1));
      }
    }
  }

  /*
   * 所有方块处理完成后，
   * 让机械臂回到 SRDF 中定义的 ready 姿态。
   */
  node->go_to_ready_position();

  /*
   * 关闭 ROS 2。
   *
   * 通知执行器、Action、订阅器等结束工作。
   */
  rclcpp::shutdown();

  // main() 正常结束
  return 0;
}
// 初始化 ROS 2
//     ↓ 创建 UR5eGripper 节点
//     ↓ 初始化 MoveIt 和夹爪 Action
//     ↓ 后台线程处理 ROS 2 回调
//     ↓ 读取放置位置 target_pose_list
//     ↓ 查询 base_link 到 cube1～cube6 的 TF
//     ↓ 对方块位置进行 X、Y、Z 补偿
//     ↓ 设置固定向下抓取姿态
//     ↓ 机械臂运动到抓取位置
//     ↓ 夹爪闭合
//     ↓ 机械臂运动到放置位置
//     ↓ 夹爪打开
//     ↓ 处理下一个方块
//     ↓ 回到 ready 姿态
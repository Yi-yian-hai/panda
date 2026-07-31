#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/action/gripper_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using namespace std::chrono_literals;

class ThreeArmActionTest : public rclcpp::Node
{
public:
  using ArmAction = control_msgs::action::FollowJointTrajectory;
  using ArmGoalHandle = rclcpp_action::ClientGoalHandle<ArmAction>;

  using GripperAction = control_msgs::action::GripperCommand;
  using GripperGoalHandle = rclcpp_action::ClientGoalHandle<GripperAction>;

  struct RobotConfig
  {
    std::string arm_action;
    std::string gripper_action;
    std::vector<std::string> arm_joints;
  };

  ThreeArmActionTest(
    const std::string & robot,
    const std::string & mode,
    double target,
    double option)
  : Node("three_arm_action_test"),
    robot_(robot),
    mode_(mode),
    target_(target),
    option_(option)
  {
    configure_robot();
    validate_arguments();
  }

  void start()
  {
    RCLCPP_INFO(
      get_logger(),
      "测试对象：%s，测试类型：%s",
      robot_.c_str(),
      mode_.c_str());

    if (mode_ == "arm") {
      prepare_arm_goal();
    } else {
      send_gripper_goal();
    }
  }

  bool done() const
  {
    return done_.load();
  }

  bool success() const
  {
    return success_.load();
  }

private:
  std::string robot_;
  std::string mode_;

  // arm 模式：目标肩关节角度
  // gripper 模式：目标夹爪位置
  double target_;

  // arm 模式：运动时间
  // gripper 模式：最大作用力
  double option_;

  RobotConfig config_;

  std::atomic_bool done_{false};
  std::atomic_bool success_{false};

  bool have_joint_state_{false};
  bool goal_sent_{false};

  std::size_t feedback_count_{0};

  std::vector<double> current_arm_positions_;

  std::chrono::steady_clock::time_point wait_start_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
    joint_state_subscription_;

  rclcpp::TimerBase::SharedPtr wait_timer_;

  rclcpp_action::Client<ArmAction>::SharedPtr arm_client_;
  rclcpp_action::Client<GripperAction>::SharedPtr gripper_client_;

  void configure_robot()
  {
    std::string prefix;

    if (robot_ == "robot1") {
      prefix = "";
      config_.arm_action =
        "/ur5e_arm_controller/follow_joint_trajectory";
      config_.gripper_action =
        "/gripper_controller/gripper_cmd";
    } else if (robot_ == "robot2") {
      prefix = "left_";
      config_.arm_action =
        "/left_ur5e_arm_controller/follow_joint_trajectory";
      config_.gripper_action =
        "/left_gripper_controller/gripper_cmd";
    } else if (robot_ == "robot3") {
      prefix = "right_";
      config_.arm_action =
        "/right_ur5e_arm_controller/follow_joint_trajectory";
      config_.gripper_action =
        "/right_gripper_controller/gripper_cmd";
    } else {
      throw std::invalid_argument(
              "机器人名称必须是 robot1、robot2 或 robot3");
    }

    config_.arm_joints = {
      prefix + "shoulder_pan_joint",
      prefix + "shoulder_lift_joint",
      prefix + "elbow_joint",
      prefix + "wrist_1_joint",
      prefix + "wrist_2_joint",
      prefix + "wrist_3_joint"
    };
  }

  void validate_arguments()
  {
    if (mode_ != "arm" && mode_ != "gripper") {
      throw std::invalid_argument(
              "测试类型必须是 arm 或 gripper");
    }

    if (mode_ == "arm") {
      // 这是测试程序的安全限制，不是 UR5e 的真实物理极限。
      if (target_ < -0.5 || target_ > 0.5) {
        throw std::invalid_argument(
                "测试肩关节角度限制为 -0.5 到 0.5 rad");
      }

      if (option_ < 1.0 || option_ > 20.0) {
        throw std::invalid_argument(
                "运动时间限制为 1 到 20 秒");
      }
    }

    if (mode_ == "gripper") {
      if (target_ < 0.0 || target_ > 0.4) {
        throw std::invalid_argument(
                "夹爪测试位置限制为 0.0 到 0.4");
      }

      if (option_ <= 0.0 || option_ > 100.0) {
        throw std::invalid_argument(
                "夹爪最大作用力限制为 0 到 100");
      }
    }
  }

  void prepare_arm_goal()
  {
    RCLCPP_INFO(
      get_logger(),
      "等待 /joint_states，读取 %s 当前六个关节位置……",
      robot_.c_str());

    joint_state_subscription_ =
      create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states",
      rclcpp::SensorDataQoS(),
      std::bind(
        &ThreeArmActionTest::joint_state_callback,
        this,
        std::placeholders::_1));

    wait_start_ = std::chrono::steady_clock::now();

    wait_timer_ = create_wall_timer(
      100ms,
      std::bind(
        &ThreeArmActionTest::check_joint_state_ready,
        this));
  }

  void joint_state_callback(
    const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    if (goal_sent_) {
      return;
    }

    std::vector<double> positions;
    positions.reserve(config_.arm_joints.size());

    for (const auto & required_joint : config_.arm_joints) {
      const auto iterator = std::find(
        msg->name.begin(),
        msg->name.end(),
        required_joint);

      if (iterator == msg->name.end()) {
        return;
      }

      const auto index = static_cast<std::size_t>(
        std::distance(msg->name.begin(), iterator));

      if (index >= msg->position.size()) {
        return;
      }

      positions.push_back(msg->position[index]);
    }

    current_arm_positions_ = positions;
    have_joint_state_ = true;
  }

  void check_joint_state_ready()
  {
    if (have_joint_state_ && !goal_sent_) {
      wait_timer_->cancel();
      send_arm_goal();
      return;
    }

    const auto elapsed =
      std::chrono::steady_clock::now() - wait_start_;

    if (elapsed > 5s) {
      wait_timer_->cancel();

      RCLCPP_ERROR(
        get_logger(),
        "5 秒内没有取得完整关节状态，停止发送目标");

      finish(false);
    }
  }

  void send_arm_goal()
  {
    goal_sent_ = true;

    arm_client_ = rclcpp_action::create_client<ArmAction>(
      this,
      config_.arm_action);

    RCLCPP_INFO(
      get_logger(),
      "等待机械臂 Action 服务：%s",
      config_.arm_action.c_str());

    if (!arm_client_->wait_for_action_server(10s)) {
      RCLCPP_ERROR(
        get_logger(),
        "机械臂 Action 服务不可用");

      finish(false);
      return;
    }

    ArmAction::Goal goal;

    goal.trajectory.joint_names = config_.arm_joints;

    trajectory_msgs::msg::JointTrajectoryPoint point;

    // 保留当前其余五个关节的位置。
    point.positions = current_arm_positions_;

    // 只改变 shoulder_pan_joint。
    point.positions.at(0) = target_;

    point.time_from_start =
      rclcpp::Duration::from_seconds(option_);

    goal.trajectory.points.push_back(point);

    RCLCPP_INFO(
      get_logger(),
      "发送机械臂目标：%s = %.4f rad，运动时间 %.2f 秒",
      config_.arm_joints.at(0).c_str(),
      target_,
      option_);

    rclcpp_action::Client<ArmAction>::SendGoalOptions options;

    options.goal_response_callback =
      [this](ArmGoalHandle::SharedPtr goal_handle)
      {
        if (!goal_handle) {
          RCLCPP_ERROR(
            get_logger(),
            "机械臂目标被控制器拒绝");

          finish(false);
          return;
        }

        RCLCPP_INFO(
          get_logger(),
          "机械臂目标已接受，等待执行结果");
      };

    options.feedback_callback =
      [this](
      ArmGoalHandle::SharedPtr,
      const std::shared_ptr<const ArmAction::Feedback> feedback)
      {
        ++feedback_count_;

        // 降低日志频率，避免终端刷出几百行。
        if (
          feedback_count_ % 20 == 0 &&
          !feedback->actual.positions.empty())
        {
          RCLCPP_INFO(
            get_logger(),
            "反馈：目标 %.4f，实际 %.4f rad",
            target_,
            feedback->actual.positions.at(0));
        }
      };

    options.result_callback =
      [this](const ArmGoalHandle::WrappedResult & result)
      {
        if (result.code == rclcpp_action::ResultCode::ABORTED) {
          RCLCPP_ERROR(get_logger(), "机械臂目标被中止");
          finish(false);
          return;
        }

        if (result.code == rclcpp_action::ResultCode::CANCELED) {
          RCLCPP_ERROR(get_logger(), "机械臂目标被取消");
          finish(false);
          return;
        }

        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_ERROR(get_logger(), "机械臂返回未知结果状态");
          finish(false);
          return;
        }

        if (!result.result) {
          RCLCPP_ERROR(get_logger(), "机械臂结果内容为空");
          finish(false);
          return;
        }

        RCLCPP_INFO(
          get_logger(),
          "控制器结果：error_code=%d，%s",
          result.result->error_code,
          result.result->error_string.c_str());

        if (result.result->error_code == 0) {
          RCLCPP_INFO(
            get_logger(),
            "机械臂运动测试成功");

          finish(true);
        } else {
          RCLCPP_ERROR(
            get_logger(),
            "机械臂运动测试失败");

          finish(false);
        }
      };

    arm_client_->async_send_goal(goal, options);
  }

  void send_gripper_goal()
  {
    goal_sent_ = true;

    gripper_client_ =
      rclcpp_action::create_client<GripperAction>(
      this,
      config_.gripper_action);

    RCLCPP_INFO(
      get_logger(),
      "等待夹爪 Action 服务：%s",
      config_.gripper_action.c_str());

    if (!gripper_client_->wait_for_action_server(10s)) {
      RCLCPP_ERROR(
        get_logger(),
        "夹爪 Action 服务不可用");

      finish(false);
      return;
    }

    GripperAction::Goal goal;

    goal.command.position = target_;
    goal.command.max_effort = option_;

    RCLCPP_INFO(
      get_logger(),
      "发送夹爪目标：position=%.4f，max_effort=%.2f",
      target_,
      option_);

    rclcpp_action::Client<GripperAction>::SendGoalOptions options;

    options.goal_response_callback =
      [this](GripperGoalHandle::SharedPtr goal_handle)
      {
        if (!goal_handle) {
          RCLCPP_ERROR(
            get_logger(),
            "夹爪目标被控制器拒绝");

          finish(false);
          return;
        }

        RCLCPP_INFO(
          get_logger(),
          "夹爪目标已接受，等待执行结果");
      };

    options.feedback_callback =
      [this](
      GripperGoalHandle::SharedPtr,
      const std::shared_ptr<const GripperAction::Feedback> feedback)
      {
        ++feedback_count_;

        if (feedback_count_ % 10 == 0) {
          RCLCPP_INFO(
            get_logger(),
            "夹爪反馈：position=%.4f，stalled=%s，reached_goal=%s",
            feedback->position,
            feedback->stalled ? "true" : "false",
            feedback->reached_goal ? "true" : "false");
        }
      };

    options.result_callback =
      [this](const GripperGoalHandle::WrappedResult & result)
      {
        if (result.code == rclcpp_action::ResultCode::ABORTED) {
          RCLCPP_ERROR(get_logger(), "夹爪目标被中止");
          finish(false);
          return;
        }

        if (result.code == rclcpp_action::ResultCode::CANCELED) {
          RCLCPP_ERROR(get_logger(), "夹爪目标被取消");
          finish(false);
          return;
        }

        if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_ERROR(get_logger(), "夹爪返回未知结果状态");
          finish(false);
          return;
        }

        if (!result.result) {
          RCLCPP_ERROR(get_logger(), "夹爪结果内容为空");
          finish(false);
          return;
        }

        RCLCPP_INFO(
          get_logger(),
          "夹爪结果：position=%.6f，effort=%.2f，"
          "stalled=%s，reached_goal=%s",
          result.result->position,
          result.result->effort,
          result.result->stalled ? "true" : "false",
          result.result->reached_goal ? "true" : "false");

        if (result.result->reached_goal) {
          RCLCPP_INFO(
            get_logger(),
            "夹爪运动测试成功");

          finish(true);
        } else {
          RCLCPP_ERROR(
            get_logger(),
            "夹爪没有到达目标位置");

          finish(false);
        }
      };

    gripper_client_->async_send_goal(goal, options);
  }

  void finish(bool succeeded)
  {
    success_.store(succeeded);
    done_.store(true);
  }
};

void print_usage(const char * program_name)
{
  std::cerr
    << "\n用法：\n\n"
    << "  机械臂：\n"
    << "  " << program_name
    << " robot1 arm 目标角度rad 运动时间sec\n\n"
    << "  夹爪：\n"
    << "  " << program_name
    << " robot1 gripper 目标位置 最大作用力\n\n"
    << "示例：\n\n"
    << "  " << program_name
    << " robot1 arm 0.20 3.0\n"
    << "  " << program_name
    << " robot2 gripper 0.20 20.0\n\n";
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  if (argc < 4) {
    print_usage(argv[0]);
    rclcpp::shutdown();
    return 1;
  }

  try {
    const std::string robot = argv[1];
    const std::string mode = argv[2];
    const double target = std::stod(argv[3]);

    double option = 0.0;

    if (argc >= 5) {
      option = std::stod(argv[4]);
    } else {
      option = (mode == "arm") ? 3.0 : 20.0;
    }

    auto node = std::make_shared<ThreeArmActionTest>(
      robot,
      mode,
      target,
      option);

    node->start();

    while (rclcpp::ok() && !node->done()) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(10ms);
    }

    const bool succeeded = node->success();

    rclcpp::shutdown();

    return succeeded ? 0 : 2;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(
      rclcpp::get_logger("three_arm_action_test"),
      "参数或程序错误：%s",
      error.what());

    print_usage(argv[0]);

    rclcpp::shutdown();
    return 1;
  }
}

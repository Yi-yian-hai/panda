#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <thread>
#include <vector>

#include <control_msgs/action/gripper_command.hpp>
#include <gazebo_msgs/srv/get_entity_state.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;
using GripperCommand = control_msgs::action::GripperCommand;

namespace
{
constexpr char kEntityName[] = "dg_mcb_outfeed_test";
constexpr char kToolLink[] = "right_robotiq_85_base_link";
constexpr char kMoveGroup[] = "right_ur_manipulator";

constexpr double kOpenPosition = 0.0;
constexpr double kClosePosition = 0.35;

// 比旧版高 2 cm，减少夹爪与传送带碰撞。
constexpr double kToolToObjectZ = 0.16;
constexpr double kPregraspHeight = 0.14;
constexpr double kLiftHeight = 0.12;
constexpr double kMinimumLift = 0.08;

constexpr int kMotionAttempts = 3;
constexpr double kStableJointDelta = 0.002;
constexpr int kStableSamples = 5;
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  const auto options = rclcpp::NodeOptions()
    .automatically_declare_parameters_from_overrides(true);
  const auto node = std::make_shared<rclcpp::Node>("robot3_pick_mcb", options);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  auto finish = [&]() {
    executor.cancel();
    if (spin_thread.joinable()) {
      spin_thread.join();
    }
    rclcpp::shutdown();
  };

  std::atomic_bool pick_ready{false};
  auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

  const auto ready_subscription = node->create_subscription<std_msgs::msg::Bool>(
    "/production_line/robot3_pick_ready",
    ready_qos,
    [&pick_ready](const std_msgs::msg::Bool::SharedPtr message) {
      pick_ready.store(message->data);
    });
  (void)ready_subscription;

  RCLCPP_INFO(node->get_logger(), "Waiting for Robot3 pick-ready signal");

  const auto ready_deadline = std::chrono::steady_clock::now() + 600s;
  while (
    rclcpp::ok() && !pick_ready.load() &&
    std::chrono::steady_clock::now() < ready_deadline)
  {
    std::this_thread::sleep_for(100ms);
  }

  if (!pick_ready.load()) {
    RCLCPP_ERROR(node->get_logger(), "Robot3 pick-ready signal timed out");
    finish();
    return 1;
  }

  const auto get_entity_client =
    node->create_client<gazebo_msgs::srv::GetEntityState>("/get_entity_state");

  if (!get_entity_client->wait_for_service(10s)) {
    RCLCPP_ERROR(node->get_logger(), "Gazebo get_entity_state service unavailable");
    finish();
    return 2;
  }

  auto read_entity_pose = [&](geometry_msgs::msg::Pose & pose) {
    auto request = std::make_shared<gazebo_msgs::srv::GetEntityState::Request>();
    request->name = kEntityName;
    request->reference_frame = "world";

    auto future = get_entity_client->async_send_request(request);
    if (future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_ERROR(node->get_logger(), "MCB state request timed out");
      return false;
    }

    const auto response = future.get();
    if (!response->success) {
      RCLCPP_ERROR(node->get_logger(), "MCB entity state request failed");
      return false;
    }

    pose = response->state.pose;
    return true;
  };

  const auto gripper_client = rclcpp_action::create_client<GripperCommand>(
    node, "/robot3/right_gripper_controller/gripper_cmd");

  auto command_gripper = [&](double position) {
    if (!gripper_client->wait_for_action_server(10s)) {
      RCLCPP_ERROR(node->get_logger(), "Robot3 gripper action unavailable");
      return false;
    }

    GripperCommand::Goal goal;
    goal.command.position = position;
    goal.command.max_effort = 100.0;

    const auto goal_future = gripper_client->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_ERROR(node->get_logger(), "Gripper goal timed out");
      return false;
    }

    const auto goal_handle = goal_future.get();
    if (!goal_handle) {
      RCLCPP_ERROR(node->get_logger(), "Gripper goal rejected");
      return false;
    }

    const auto result_future = gripper_client->async_get_result(goal_handle);
    if (result_future.wait_for(15s) != std::future_status::ready) {
      RCLCPP_ERROR(node->get_logger(), "Gripper result timed out");
      return false;
    }

    const auto result = result_future.get();
    return result.code == rclcpp_action::ResultCode::SUCCEEDED &&
           result.result && result.result->reached_goal;
  };

  const auto lock_client = node->create_client<std_srvs::srv::Trigger>(
    "/production_line/lock_robot3_mcb");
  const auto unlock_client = node->create_client<std_srvs::srv::Trigger>(
    "/production_line/unlock_robot3_mcb");

  auto call_trigger = [&](
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
    const char * service_name)
  {
    if (!client->wait_for_service(10s)) {
      RCLCPP_ERROR(node->get_logger(), "%s unavailable", service_name);
      return false;
    }

    const auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto future = client->async_send_request(request);

    if (future.wait_for(5s) != std::future_status::ready) {
      RCLCPP_ERROR(node->get_logger(), "%s timed out", service_name);
      return false;
    }

    const auto response = future.get();
    if (!response->success) {
      RCLCPP_ERROR(
        node->get_logger(), "%s failed: %s",
        service_name, response->message.c_str());
      return false;
    }

    return true;
  };

  geometry_msgs::msg::Pose object_start;
  if (!read_entity_pose(object_start)) {
    finish();
    return 3;
  }

  RCLCPP_INFO(
    node->get_logger(), "MCB position: x=%.3f y=%.3f z=%.3f",
    object_start.position.x,
    object_start.position.y,
    object_start.position.z);

  std::this_thread::sleep_for(2s);

  moveit::planning_interface::MoveGroupInterface move_group(node, kMoveGroup);
  move_group.setPoseReferenceFrame("world");
  move_group.setEndEffectorLink(kToolLink);
  move_group.setPlanningTime(8.0);
  move_group.setNumPlanningAttempts(8);
  move_group.setMaxVelocityScalingFactor(0.06);
  move_group.setMaxAccelerationScalingFactor(0.06);
  move_group.setGoalPositionTolerance(0.008);
  move_group.setGoalOrientationTolerance(0.08);

  if (!move_group.startStateMonitor(10.0)) {
    RCLCPP_ERROR(node->get_logger(), "Robot3 joint state unavailable");
    finish();
    return 4;
  }

  auto wait_for_arm_settle = [&](std::chrono::milliseconds timeout) {
    auto previous = move_group.getCurrentJointValues();
    if (previous.size() != 6) {
      return false;
    }

    int stable_count = 0;
    const auto deadline = std::chrono::steady_clock::now() + timeout;

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(100ms);

      const auto current = move_group.getCurrentJointValues();
      if (current.size() != previous.size()) {
        previous = current;
        stable_count = 0;
        continue;
      }

      double max_delta = 0.0;
      for (std::size_t i = 0; i < current.size(); ++i) {
        max_delta = std::max(max_delta, std::abs(current[i] - previous[i]));
      }

      if (max_delta < kStableJointDelta) {
        ++stable_count;
        if (stable_count >= kStableSamples) {
          return true;
        }
      } else {
        stable_count = 0;
      }

      previous = current;
    }

    return false;
  };

  auto move_to_pose = [&](
    const geometry_msgs::msg::Pose & target,
    const char * label)
  {
    for (int attempt = 1; attempt <= kMotionAttempts; ++attempt) {
      move_group.stop();
      move_group.clearPoseTargets();

      if (!wait_for_arm_settle(4s)) {
        RCLCPP_WARN(
          node->get_logger(),
          "%s: arm did not fully settle before attempt %d",
          label, attempt);
      }

      move_group.setStartStateToCurrentState();

      if (!move_group.setPoseTarget(target, kToolLink)) {
        RCLCPP_ERROR(node->get_logger(), "%s pose target rejected", label);
        return false;
      }

      moveit::planning_interface::MoveGroupInterface::Plan plan;
      const bool planned = static_cast<bool>(move_group.plan(plan));
      move_group.clearPoseTargets();

      if (!planned) {
        RCLCPP_WARN(
          node->get_logger(),
          "%s planning failed on attempt %d/%d",
          label, attempt, kMotionAttempts);
        std::this_thread::sleep_for(500ms);
        continue;
      }

      if (static_cast<bool>(move_group.execute(plan))) {
        std::this_thread::sleep_for(500ms);
        wait_for_arm_settle(3s);
        return true;
      }

      RCLCPP_WARN(
        node->get_logger(),
        "%s execution failed on attempt %d/%d; replanning from current state",
        label, attempt, kMotionAttempts);

      move_group.stop();
      std::this_thread::sleep_for(800ms);
    }

    RCLCPP_ERROR(node->get_logger(), "%s failed after retries", label);
    return false;
  };

  const auto current_pose = move_group.getCurrentPose(kToolLink).pose;

  auto grasp_pose = current_pose;
  grasp_pose.position.x = object_start.position.x;
  grasp_pose.position.y = object_start.position.y;
  grasp_pose.position.z = object_start.position.z + kToolToObjectZ;

  auto pregrasp_pose = grasp_pose;
  pregrasp_pose.position.z += kPregraspHeight;

  if (!command_gripper(kOpenPosition)) {
    RCLCPP_ERROR(node->get_logger(), "Failed to open Robot3 gripper");
    finish();
    return 5;
  }

  if (!move_to_pose(pregrasp_pose, "pregrasp")) {
    finish();
    return 6;
  }

  if (!move_to_pose(grasp_pose, "descend")) {
    finish();
    return 7;
  }

  if (!command_gripper(kClosePosition)) {
    RCLCPP_ERROR(node->get_logger(), "Failed to close Robot3 gripper");
    finish();
    return 8;
  }

  // 夹爪闭合会引起轻微接触和关节漂移；先等待物理系统稳定。
  std::this_thread::sleep_for(1200ms);
  wait_for_arm_settle(4s);

  if (!call_trigger(lock_client, "/production_line/lock_robot3_mcb")) {
    finish();
    return 9;
  }

  std::this_thread::sleep_for(300ms);

  // 从实际末端位置抬升，而不是从理论抓取位姿抬升。
  auto lift_pose = move_group.getCurrentPose(kToolLink).pose;
  lift_pose.position.z += kLiftHeight;

  if (!move_to_pose(lift_pose, "lift")) {
    call_trigger(unlock_client, "/production_line/unlock_robot3_mcb");
    finish();
    return 10;
  }

  std::this_thread::sleep_for(800ms);

  geometry_msgs::msg::Pose object_end;
  if (!read_entity_pose(object_end)) {
    call_trigger(unlock_client, "/production_line/unlock_robot3_mcb");
    finish();
    return 11;
  }

  const double raised = object_end.position.z - object_start.position.z;
  if (raised < kMinimumLift) {
    RCLCPP_ERROR(
      node->get_logger(), "MCB lift verification failed: %.3f m", raised);
    call_trigger(unlock_client, "/production_line/unlock_robot3_mcb");
    finish();
    return 12;
  }

  RCLCPP_INFO(
    node->get_logger(),
    "[ROBOT3_PICK_PASS] Robot3 lifted MCB by %.3f m", raised);

  finish();
  return 0;
}

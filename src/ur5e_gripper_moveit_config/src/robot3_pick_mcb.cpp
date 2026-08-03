#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <thread>

#include <control_msgs/action/gripper_command.hpp>
#include <gazebo_msgs/srv/get_entity_state.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;

static constexpr char GROUP[] = "right_ur_manipulator";
static constexpr char TOOL[] = "right_robotiq_85_base_link";
static constexpr char ENTITY[] = "dg_mcb_outfeed_test";
static constexpr double SPEED = 0.08;

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions()
    .automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>(
    "robot3_pick_mcb", options);

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  auto finish = [&]() {
    executor.cancel();
    if (spin_thread.joinable()) spin_thread.join();
    if (rclcpp::ok()) rclcpp::shutdown();
  };

  std::atomic_bool pick_ready{false};
  auto ready_sub = node->create_subscription<std_msgs::msg::Bool>(
    "/production_line/robot3_pick_ready",
    rclcpp::QoS(1).transient_local().reliable(),
    [&pick_ready](std_msgs::msg::Bool::ConstSharedPtr msg) {
      pick_ready.store(msg->data);
    });

  const auto deadline = std::chrono::steady_clock::now() + 15s;
  while (rclcpp::ok() && !pick_ready.load() &&
         std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(100ms);

  if (!pick_ready.load()) {
    RCLCPP_ERROR(node->get_logger(), "Robot3 pick-ready timeout");
    finish();
    return 1;
  }

  auto entity_client = node->create_client<gazebo_msgs::srv::GetEntityState>("/get_entity_state");
  auto lock_client = node->create_client<std_srvs::srv::Trigger>("/production_line/lock_robot3_mcb");
  auto gripper_client = rclcpp_action::create_client<control_msgs::action::GripperCommand>(
    node, "/robot3/right_gripper_controller/gripper_cmd");

  auto get_object_pose = [&]() {
    if (!entity_client->wait_for_service(10s))
      throw std::runtime_error("get_entity_state unavailable");

    auto request = std::make_shared<gazebo_msgs::srv::GetEntityState::Request>();
    request->name = ENTITY;
    request->reference_frame = "world";
    auto future = entity_client->async_send_request(request);

    if (future.wait_for(5s) != std::future_status::ready)
      throw std::runtime_error("MCB pose timeout");

    auto response = future.get();
    if (!response->success)
      throw std::runtime_error("MCB entity not found");
    return response->state.pose;
  };

  auto command_gripper = [&](double position) {
    if (!gripper_client->wait_for_action_server(10s)) return false;

    control_msgs::action::GripperCommand::Goal goal;
    goal.command.position = position;
    goal.command.max_effort = 40.0;

    auto sent = gripper_client->async_send_goal(goal);
    if (sent.wait_for(5s) != std::future_status::ready) return false;
    auto handle = sent.get();
    if (!handle) return false;

    auto result = gripper_client->async_get_result(handle);
    if (result.wait_for(20s) != std::future_status::ready) return false;
    auto wrapped = result.get();
    return wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
           wrapped.result && wrapped.result->reached_goal;
  };

  moveit::planning_interface::MoveGroupInterface move_group(node, GROUP);
  move_group.setPoseReferenceFrame("world");
  move_group.setEndEffectorLink(TOOL);
  move_group.setPlanningTime(8.0);
  move_group.setNumPlanningAttempts(8);
  move_group.setMaxVelocityScalingFactor(SPEED);
  move_group.setMaxAccelerationScalingFactor(SPEED);
  move_group.setGoalPositionTolerance(0.01);
  move_group.setGoalOrientationTolerance(0.05);

  if (!move_group.startStateMonitor(10.0)) {
    RCLCPP_ERROR(node->get_logger(), "Robot3 state unavailable");
    finish();
    return 2;
  }

  auto move_pose = [&](const geometry_msgs::msg::Pose& target,
                       const char* label) {
    move_group.setStartStateToCurrentState();
    move_group.setPoseTarget(target, TOOL);

    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const bool planned = static_cast<bool>(move_group.plan(plan));
    if (!planned) {
      RCLCPP_ERROR(node->get_logger(), "%s planning failed", label);
      move_group.clearPoseTargets();
      return false;
    }

    const bool executed = static_cast<bool>(move_group.execute(plan));
    move_group.clearPoseTargets();
    if (!executed)
      RCLCPP_ERROR(node->get_logger(), "%s execution failed", label);
    return executed;
  };

  geometry_msgs::msg::Pose object_pose;
  try {
    object_pose = get_object_pose();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    finish();
    return 3;
  }

  const double initial_object_z = object_pose.position.z;

  if (!command_gripper(0.0)) {
    RCLCPP_ERROR(node->get_logger(), "Gripper open failed");
    finish();
    return 4;
  }

  auto target = move_group.getCurrentPose(TOOL).pose;
  target.position.x = object_pose.position.x;
  target.position.y = object_pose.position.y;
  target.position.z = object_pose.position.z + 0.26;

  if (!move_pose(target, "pregrasp")) {
    finish();
    return 5;
  }

  target.position.z = object_pose.position.z + 0.14;
  if (!move_pose(target, "descent")) {
    finish();
    return 6;
  }

  if (!command_gripper(0.35)) {
    RCLCPP_ERROR(node->get_logger(), "Gripper close failed");
    finish();
    return 7;
  }

  if (!lock_client->wait_for_service(10s)) {
    RCLCPP_ERROR(node->get_logger(), "MCB lock service unavailable");
    finish();
    return 8;
  }

  auto lock_request =
    std::make_shared<std_srvs::srv::Trigger::Request>();
  auto lock_future = lock_client->async_send_request(lock_request);

  if (lock_future.wait_for(5s) != std::future_status::ready) {
    RCLCPP_ERROR(node->get_logger(), "MCB lock timeout");
    finish();
    return 9;
  }

  auto lock_response = lock_future.get();
  if (!lock_response->success) {
    RCLCPP_ERROR(node->get_logger(), "MCB lock failed");
    finish();
    return 10;
  }

  target.position.z += 0.10;
  if (!move_pose(target, "lift")) {
    finish();
    return 11;
  }

  std::this_thread::sleep_for(1s);

  geometry_msgs::msg::Pose final_pose;
  try {
    final_pose = get_object_pose();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    finish();
    return 12;
  }

  const double rise = final_pose.position.z - initial_object_z;
  if (rise < 0.08) {
    RCLCPP_ERROR(node->get_logger(), "MCB rise too small: %.3f", rise);
    finish();
    return 13;
  }

  RCLCPP_INFO(node->get_logger(),
    "[ROBOT3_PICK_PASS] MCB lifted %.3f m", rise);
  finish();
  return 0;
}

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

using namespace std::chrono_literals;

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions()
    .automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("robot3_moveit_smoke", options);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  auto finish = [&]() {
    executor.cancel();
    if (spin_thread.joinable()) spin_thread.join();
    rclcpp::shutdown();
  };

  std::this_thread::sleep_for(4s);
  moveit::planning_interface::MoveGroupInterface move_group(
    node, "right_ur_manipulator");

  move_group.setPlanningTime(5.0);
  move_group.setNumPlanningAttempts(5);
  move_group.setMaxVelocityScalingFactor(0.1);
  move_group.setMaxAccelerationScalingFactor(0.1);

  if (!move_group.startStateMonitor(10.0)) {
    RCLCPP_ERROR(node->get_logger(), "Robot3 joint state unavailable");
    finish();
    return 1;
  }

  const auto original = move_group.getCurrentJointValues();
  if (original.size() != 6) {
    RCLCPP_ERROR(node->get_logger(), "Expected 6 Robot3 arm joints, got %zu", original.size());
    finish();
    return 2;
  }

  auto move_once = [&](const std::vector<double>& target, const char* label) {
    move_group.setStartStateToCurrentState();
    if (!move_group.setJointValueTarget(target)) {
      RCLCPP_ERROR(node->get_logger(), "%s target rejected", label);
      return false;
    }
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (!static_cast<bool>(move_group.plan(plan))) {
      RCLCPP_ERROR(node->get_logger(), "%s planning failed", label);
      return false;
    }
    if (!static_cast<bool>(move_group.execute(plan))) {
      RCLCPP_ERROR(node->get_logger(), "%s execution failed", label);
      return false;
    }
    return true;
  };

  auto target = original;
  target.back() += original.back() >= 0.0 ? -0.08 : 0.08;

  if (!move_once(target, "offset")) {
    finish();
    return 3;
  }

  std::this_thread::sleep_for(500ms);

  if (!move_once(original, "return")) {
    finish();
    return 4;
  }

  RCLCPP_INFO(node->get_logger(), "[ROBOT3_SMOKE_PASS] Robot3 moved and returned");
  finish();
  return 0;
}

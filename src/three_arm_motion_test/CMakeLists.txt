cmake_minimum_required(VERSION 3.8)
project(three_arm_motion_test)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(
  three_arm_action_test
  src/three_arm_action_test.cpp
)

ament_target_dependencies(
  three_arm_action_test
  rclcpp
  rclcpp_action
  control_msgs
  trajectory_msgs
  sensor_msgs
)

target_compile_features(
  three_arm_action_test
  PUBLIC cxx_std_17
)

install(
  TARGETS three_arm_action_test
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

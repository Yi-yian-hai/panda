cmake_minimum_required(VERSION 3.8)
project(ur5e_gripper_moveit_config)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

install(
  DIRECTORY
    config
    launch
    rviz
    urdf
    srdf
    gazebo
  DESTINATION share/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_robot2_robot3_moveit_config test/test_robot2_robot3_moveit_config.py TIMEOUT 90)
  ament_lint_auto_find_test_dependencies()
endif()

install(PROGRAMS
  scripts/robot2_robot3_joint_state_filter.py
  scripts/robot3_object_follower.py
  DESTINATION lib/${PROJECT_NAME}
)

find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

add_executable(robot3_moveit_smoke src/robot3_moveit_smoke.cpp)
ament_target_dependencies(
  robot3_moveit_smoke
  rclcpp
  moveit_ros_planning_interface
)

install(TARGETS robot3_moveit_smoke
  DESTINATION lib/${PROJECT_NAME}
)

find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(robot3_pick_mcb src/robot3_pick_mcb.cpp)
ament_target_dependencies(robot3_pick_mcb
  rclcpp rclcpp_action control_msgs gazebo_msgs
  geometry_msgs std_msgs std_srvs
  moveit_ros_planning_interface
)

install(TARGETS robot3_pick_mcb
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

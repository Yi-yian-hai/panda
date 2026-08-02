cmake_minimum_required(VERSION 3.8)

project(production_line_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
  )
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(conveyorbelt_msgs REQUIRED)

add_executable(
  outfeed_auto_stop_node
  src/outfeed_auto_stop_node.cpp
)

ament_target_dependencies(
  outfeed_auto_stop_node
  rclcpp
  sensor_msgs
  std_msgs
  conveyorbelt_msgs
)

install(
  TARGETS outfeed_auto_stop_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.8)

project(production_line_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY
    launch
    worlds
    config
    models
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/spawn_electrical_showcase.sh
    scripts/spawn_outfeed_mcb_test.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS production_line_bringup/moveit_system_status_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME moveit_system_status_node
)

ament_package()

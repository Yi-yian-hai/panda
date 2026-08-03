cmake_minimum_required(VERSION 3.8)

project(production_line_bringup)

find_package(ament_cmake REQUIRED)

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

ament_package()

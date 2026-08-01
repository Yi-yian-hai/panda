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

ament_package()

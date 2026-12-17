cmake_minimum_required(VERSION 3.8)
project(phoenyx_i_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    launch
    rviz
    worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

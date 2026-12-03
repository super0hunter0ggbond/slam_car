cmake_minimum_required(VERSION 3.8)
project(robot_teleop)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch systemd
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/joy_teleop.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()

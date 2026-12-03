cmake_minimum_required(VERSION 3.8)
project(serial_bridge_mcu)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(mcu_serial_node src/mcu_serial_node.cpp)
target_include_directories(mcu_serial_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(mcu_serial_node PUBLIC c_std_99 cxx_std_17)
ament_target_dependencies(mcu_serial_node
  rclcpp geometry_msgs nav_msgs sensor_msgs tf2_ros)

install(TARGETS mcu_serial_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/imu_monitor.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_chassis_protocol test/test_chassis_protocol.cpp)
  target_include_directories(test_chassis_protocol PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_compile_features(test_chassis_protocol PRIVATE cxx_std_17)
endif()

ament_package()

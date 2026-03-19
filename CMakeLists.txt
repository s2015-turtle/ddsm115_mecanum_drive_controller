cmake_minimum_required(VERSION 3.8)
project(ddsm115_mecanum_drive_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ddsm115_ros2_driver REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(ddsm115_mecanum_drive_node
  src/ddsm115_mecanum_drive_node.cpp
)

target_compile_features(ddsm115_mecanum_drive_node PUBLIC cxx_std_20)
ament_target_dependencies(ddsm115_mecanum_drive_node
  ddsm115_ros2_driver
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  tf2_ros
)

install(TARGETS
  ddsm115_mecanum_drive_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

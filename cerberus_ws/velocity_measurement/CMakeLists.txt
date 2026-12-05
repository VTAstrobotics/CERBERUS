cmake_minimum_required(VERSION 3.8)
project(velocity_measurement)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(isaac_ros_visual_slam_interfaces REQUIRED)

add_executable(velocity_measurement src/velocity_measurement.cpp)
target_compile_features(velocity_measurement PUBLIC cxx_std_17)
ament_target_dependencies(velocity_measurement
  rclcpp nav_msgs geometry_msgs isaac_ros_visual_slam_interfaces)

install(TARGETS velocity_measurement DESTINATION lib/${PROJECT_NAME})

ament_package()
cmake_minimum_required(VERSION 3.8)
project(vel_monitor)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(isaac_ros_visual_slam_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(vel_monitor src/vel_monitor.cpp)
target_compile_features(vel_monitor PUBLIC cxx_std_17)

target_include_directories(vel_monitor PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

add_executable(vel_monitor src/main.cpp src/vel_monitor.cpp)
target_link_libraries(vel_monitor Eigen3::Eigen)
target_compile_features(vel_monitor PUBLIC cxx_std_17)

target_include_directories(vel_monitor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(vel_monitor rclcpp nav_msgs isaac_ros_visual_slam_interfaces)

install(TARGETS vel_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

install(TARGETS
  vel_monitor
  EXPORT vel_monitor
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)



ament_package()
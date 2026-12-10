cmake_minimum_required(VERSION 3.8)
project(motor_generic)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(motor_messages REQUIRED)

add_library(motor_generic SHARED
  src/motor.cpp
)

ament_target_dependencies(motor_generic 
  rclcpp 
  motor_messages
  )

target_include_directories(motor_generic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  )

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  motor_generic
  EXPORT export_motor_generic
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(export_motor_generic HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp motor_messages)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

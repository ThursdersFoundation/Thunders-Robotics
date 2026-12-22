cmake_minimum_required(VERSION 3.8)
project(thunders_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(thunders_interfaces REQUIRED)

# Pure kinematics library (no ROS dependencies, unit-testable on a host).
add_library(diff_drive_core src/diff_drive_controller.cpp)
target_include_directories(diff_drive_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Velocity shaping node: /cmd_vel -> clamped + slew-limited MotorCommand.
add_executable(velocity_controller src/velocity_controller.cpp)
target_link_libraries(velocity_controller diff_drive_core)
ament_target_dependencies(velocity_controller
  rclcpp geometry_msgs std_msgs thunders_interfaces)

# Wheel odometry node: MotorStatus + IMU -> /odom + TF + reset service.
add_executable(odometry_controller src/odometry_controller.cpp)
target_link_libraries(odometry_controller diff_drive_core)
ament_target_dependencies(odometry_controller
  rclcpp geometry_msgs nav_msgs sensor_msgs tf2 tf2_ros thunders_interfaces)

install(TARGETS diff_drive_core EXPORT export_thunders_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS velocity_controller odometry_controller
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_diff_drive test/test_diff_drive.cpp)
  target_link_libraries(test_diff_drive diff_drive_core)

  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(diff_drive_core)
ament_export_targets(export_thunders_control HAS_LIBRARY_TARGET)
ament_package()

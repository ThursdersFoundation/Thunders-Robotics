cmake_minimum_required(VERSION 3.8)
project(thunders_bringup)

find_package(ament_cmake REQUIRED)

# Launch files + configs + the system_check utility.
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/system_check.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

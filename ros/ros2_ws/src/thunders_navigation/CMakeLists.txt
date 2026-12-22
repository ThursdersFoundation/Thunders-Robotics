cmake_minimum_required(VERSION 3.8)
project(thunders_navigation)

find_package(ament_cmake REQUIRED)

# Data + scripts package: install configs, maps, the behavior tree, launch
# files and the save_map utility.
install(DIRECTORY config maps behavior_trees launch
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/save_map.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

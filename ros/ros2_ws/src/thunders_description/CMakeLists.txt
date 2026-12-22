cmake_minimum_required(VERSION 3.8)
project(thunders_description)

find_package(ament_cmake REQUIRED)

# Pure data package: install the model, meshes, RViz config and launch files.
install(DIRECTORY urdf meshes rviz config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

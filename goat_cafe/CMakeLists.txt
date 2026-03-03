cmake_minimum_required(VERSION 3.8)
project(goat_cafe)

find_package(ament_cmake REQUIRED)

# Install the worlds directory
install(
  DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
)

# Install the models directory (cafe building + tables with meshes)
install(
  DIRECTORY models/
  DESTINATION share/${PROJECT_NAME}/models
)

# Install the launch files
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

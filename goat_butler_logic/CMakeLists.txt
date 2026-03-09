cmake_minimum_required(VERSION 3.8)
project(goat_butler_logic)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(goat_butler_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# ── Executable ────────────────────────────────────────────────────────────────
add_executable(butler_node
  src/main.cpp
  src/bt_nodes.cpp
)

target_include_directories(butler_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
)

ament_target_dependencies(butler_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
  std_msgs
  goat_butler_interfaces
  ament_index_cpp
  behaviortree_cpp_v3
)

target_link_libraries(butler_node
  yaml-cpp
)

# ── Install ───────────────────────────────────────────────────────────────────
install(TARGETS butler_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config behavior_trees launch
  DESTINATION share/${PROJECT_NAME}
)

# ── Python GUI script ──────────────────────────────────────────────────────────
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(goat_butler_logic)

install(PROGRAMS
  goat_butler_logic/butler_gui.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME butler_gui
)

install(PROGRAMS
  goat_butler_logic/butler_cli.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME butler_cli
)

ament_package()

cmake_minimum_required(VERSION 3.8)
project(sauvc_task4_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)

# ── bt_executor_main (C++ node) ───────────────────────────────────────────────
add_executable(bt_executor_main
  src/bt_executor_main.cpp
  src/bt_nodes.cpp
)
target_include_directories(bt_executor_main PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(bt_executor_main
  rclcpp
  std_msgs
  geometry_msgs
  behaviortree_cpp
)

# ── install ────────────────────────────────────────────────────────────────────
install(TARGETS bt_executor_main
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/mock_arena_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY bt_trees
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()

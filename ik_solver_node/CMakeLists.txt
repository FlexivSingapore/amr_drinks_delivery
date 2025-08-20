cmake_minimum_required(VERSION 3.8)
project(ik_solver_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(YAML-CPP REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(custom_interfaces REQUIRED)

include_directories(
  include
  ${YAML_CPP_INCLUDE_DIRS}
)

add_executable(ik_solver_node src/ik_solver_node.cpp)

ament_target_dependencies(ik_solver_node
  rclcpp
  std_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  YAML-CPP
  custom_interfaces
)

target_link_libraries(ik_solver_node
  ${YAML_CPP_LIBRARIES}
)

install(TARGETS ik_solver_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()


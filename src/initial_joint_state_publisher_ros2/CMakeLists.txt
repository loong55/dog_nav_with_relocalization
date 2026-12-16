cmake_minimum_required(VERSION 3.10)
project(initial_joint_state_publisher_ros2)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-Wall -Werror)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(initial_joint_state_publisher_node src/initial_joint_state_publisher_node.cpp)
ament_target_dependencies(initial_joint_state_publisher_node rclcpp sensor_msgs)

install(
  TARGETS initial_joint_state_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

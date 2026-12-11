cmake_minimum_required(VERSION 3.8)
project(hand_tf_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(urdfdom REQUIRED)

add_executable(joint_state_adapter src/joint_state_adapter.cpp)
ament_target_dependencies(joint_state_adapter rclcpp sensor_msgs diagnostic_msgs robot_interfaces)
target_include_directories(joint_state_adapter PRIVATE ${urdfdom_INCLUDE_DIRS})
target_link_libraries(joint_state_adapter ${urdfdom_LIBRARIES})

add_executable(wait_for_topic src/wait_for_topic.cpp)
ament_target_dependencies(wait_for_topic rclcpp)

install(TARGETS
  joint_state_adapter
  wait_for_topic
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch description DESTINATION share/${PROJECT_NAME})

ament_package()

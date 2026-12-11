cmake_minimum_required(VERSION 3.8)
project(t4_ik_bench)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmIkResult.msg"
  "srv/ArmIk.srv"
  DEPENDENCIES geometry_msgs std_msgs trajectory_msgs
)

add_executable(arm_ik_service src/arm_ik_service.cpp)
ament_target_dependencies(arm_ik_service
  rclcpp
  moveit_core
  moveit_ros_planning
  pluginlib
  geometry_msgs
  moveit_msgs
  sensor_msgs
  std_msgs
  trajectory_msgs
  ament_index_cpp)
target_link_libraries(arm_ik_service Eigen3::Eigen)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(arm_ik_service "${cpp_typesupport_target}")

install(TARGETS arm_ik_service DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()

cmake_minimum_required(VERSION 3.8)
project(hand_ankle_transform)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(ankle_p2s_node src/ankle_p2s_node.cpp src/ankle_transform.cpp)
target_include_directories(ankle_p2s_node PRIVATE include)
target_link_libraries(ankle_p2s_node Eigen3::Eigen)
ament_target_dependencies(ankle_p2s_node rclcpp robot_interfaces)

install(TARGETS ankle_p2s_node DESTINATION lib/${PROJECT_NAME})

ament_package()

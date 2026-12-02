cmake_minimum_required(VERSION 3.10)
project(vqf)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(vqf_node
  src/vqf_node.cpp
  src/vqf.cpp)
target_include_directories(vqf_node PRIVATE src)
ament_target_dependencies(vqf_node rclcpp sensor_msgs geometry_msgs tf2 tf2_ros)

install(TARGETS vqf_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()

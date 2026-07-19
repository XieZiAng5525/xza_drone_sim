cmake_minimum_required(VERSION 3.8)
project(drone_map)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(map_server_node src/map_server_node.cpp)
ament_target_dependencies(map_server_node rclcpp visualization_msgs geometry_msgs)

install(TARGETS map_server_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()

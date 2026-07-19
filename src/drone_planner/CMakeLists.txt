cmake_minimum_required(VERSION 3.8)
project(drone_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED) # 【核心添加】

add_executable(square_mission_node src/square_mission_node.cpp)
ament_target_dependencies(square_mission_node
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs # 【核心添加】
)

install(TARGETS
  square_mission_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

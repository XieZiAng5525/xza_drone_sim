cmake_minimum_required(VERSION 3.8)
project(drone_dynamics)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# 声明可执行文件
add_executable(quadrotor_dynamics_node src/quadrotor_dynamics_node.cpp)

# 统一使用 ament 管理所有依赖项，避免关键字冲突
ament_target_dependencies(quadrotor_dynamics_node
  rclcpp
  std_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
)

# 安装规则
install(TARGETS quadrotor_dynamics_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()

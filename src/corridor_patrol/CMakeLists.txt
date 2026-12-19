cmake_minimum_required(VERSION 3.8)
project(corridor_patrol)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(corridor_interfaces REQUIRED)

# 巡检路径跟随节点：消费 /inspection/enabled，发布 /patrol/cmd_vel（由控制面限幅转发到 /cmd_vel）
add_executable(patrol_node src/patrol_node.cpp)
ament_target_dependencies(patrol_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  corridor_interfaces
)

install(TARGETS patrol_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

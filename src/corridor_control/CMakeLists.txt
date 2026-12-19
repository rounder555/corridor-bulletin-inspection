cmake_minimum_required(VERSION 3.8)
project(corridor_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(corridor_interfaces REQUIRED)

add_executable(inspection_control_node src/inspection_control_node.cpp)
ament_target_dependencies(inspection_control_node
  rclcpp std_msgs geometry_msgs corridor_interfaces)

install(TARGETS inspection_control_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY web
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

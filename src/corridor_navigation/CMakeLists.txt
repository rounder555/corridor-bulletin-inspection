cmake_minimum_required(VERSION 3.8)
project(corridor_navigation)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(gazebo_msgs REQUIRED)

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME}
)

add_executable(nav_bridge_node src/nav_bridge_node.cpp)
ament_target_dependencies(nav_bridge_node
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs gazebo_msgs)

add_executable(make_map_from_world src/make_map_from_world.cpp)
ament_target_dependencies(make_map_from_world ament_index_cpp)

install(TARGETS nav_bridge_node make_map_from_world
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

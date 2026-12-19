cmake_minimum_required(VERSION 3.8)
project(corridor_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(odom_path_publisher src/odom_path_publisher.cpp)
ament_target_dependencies(odom_path_publisher rclcpp nav_msgs geometry_msgs)

add_executable(pedestrian_mover src/pedestrian_mover.cpp)
ament_target_dependencies(pedestrian_mover rclcpp gazebo_msgs geometry_msgs)

add_executable(camera_frame_republisher src/camera_frame_republisher.cpp)
ament_target_dependencies(camera_frame_republisher rclcpp sensor_msgs)

add_executable(depth_points_publisher src/depth_points_publisher.cpp)
ament_target_dependencies(depth_points_publisher rclcpp sensor_msgs)

add_executable(world_properties_server src/world_properties_server.cpp)
ament_target_dependencies(world_properties_server rclcpp gazebo_msgs geometry_msgs)

# T-0005 结构化日志（§5 冻结字段，10 Hz state 行）
add_executable(record_node src/record_node.cpp)
ament_target_dependencies(record_node rclcpp nav_msgs)

install(TARGETS
  odom_path_publisher
  pedestrian_mover
  camera_frame_republisher
  depth_points_publisher
  world_properties_server
  record_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.8)
project(corridor_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(corridor_interfaces REQUIRED)
find_package(gazebo_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)

# 公告栏候选检测节点（时间同步 + 彩色/深度/雷达融合）
add_executable(notice_detection_node src/notice_detection_node.cpp)
ament_target_dependencies(notice_detection_node
  rclcpp
  sensor_msgs
  std_msgs
  corridor_interfaces
)

install(TARGETS notice_detection_node
  DESTINATION lib/${PROJECT_NAME}
)

# AC-8 可复现采样工具：ros2 run corridor_perception sample_notice_detections --out /tmp/t0002_samples
add_executable(sample_notice_detections src/sample_notice_detections.cpp)
ament_target_dependencies(sample_notice_detections
  rclcpp
  sensor_msgs
  std_msgs
  corridor_interfaces
  gazebo_msgs
  tf2_ros
  tf2_geometry_msgs
)
target_link_libraries(sample_notice_detections ${OpenCV_LIBS})

install(TARGETS sample_notice_detections
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

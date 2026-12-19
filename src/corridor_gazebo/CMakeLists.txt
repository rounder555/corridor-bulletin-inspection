cmake_minimum_required(VERSION 3.8)
project(corridor_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED)

install(DIRECTORY worlds models launch config scripts
  DESTINATION share/${PROJECT_NAME}
)

# 纹理生成工具（C++ 版，原 gen_textures.py）：写 share 下的 models/bulletin_0x
add_executable(gen_textures src/gen_textures.cpp)
ament_target_dependencies(gen_textures ament_index_cpp)
target_link_libraries(gen_textures ${OpenCV_LIBS})

install(TARGETS gen_textures
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

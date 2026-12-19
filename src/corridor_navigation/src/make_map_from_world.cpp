// corridor_navigation/src/make_map_from_world.cpp
//
// 从场景真值几何生成 Nav2 静态栅格地图（T-0008 / D-038）—— C++ 版。
//
// 地图来源＝corridor.world 的已知几何（不是激光实测），因此改场景必须同步改本文件：
//   - 走廊 20 m × 3 m（内壁 x=±10.0、y=±1.5，墙体向内视为实心）；
//   - 垃圾桶 (-8,+1)/(+8,-1) r=0.15；花盆 (-4,-1)/(+4,+1) r=0.18；
//   - 篮球 (-4,0)/(4,0) r=0.12；公告栏贴墙（0.01 m 凸出，栅格分辨率下并入墙体）；
//   - 动态行人不画进静态图（由代价地图障碍层实时避让）。
//
// 用法：ros2 run corridor_navigation make_map_from_world [输出目录]
// 输出：corridor.pgm + corridor.yaml（0.05 m/px，origin=(-10.2,-1.7)）

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace
{

constexpr double kRes = 0.05;
constexpr double kXMin = -10.2;
constexpr double kXMax = 10.2;
constexpr double kYMin = -1.7;
constexpr double kYMax = 1.7;

constexpr double kHallX = 10.0;  // 走廊内壁 x=±10.0
constexpr double kHallY = 1.5;   // 走廊内壁 y=±1.5

constexpr unsigned char kFree = 254;
constexpr unsigned char kOccupied = 0;

struct Obstacle
{
  double x;
  double y;
  double r;
};

const Obstacle kObstacles[] = {
  {-8.0, 1.0, 0.15},  // trash
  {8.0, -1.0, 0.15},  // trash
  {-4.0, -1.0, 0.18}, // pot
  {4.0, 1.0, 0.18},   // pot
  {-4.0, 0.0, 0.12},  // ball
  {4.0, 0.0, 0.12},   // ball
};

}  // namespace

int main(int argc, char ** argv)
{
  std::string out_dir;
  if (argc > 1) {
    out_dir = argv[1];
  } else {
    out_dir = ament_index_cpp::get_package_share_directory("corridor_navigation") + "/maps";
  }

  const int width = static_cast<int>(std::lround((kXMax - kXMin) / kRes));
  const int height = static_cast<int>(std::lround((kYMax - kYMin) / kRes));
  std::vector<unsigned char> data(static_cast<size_t>(width) * height, kFree);

  for (int row = 0; row < height; ++row) {
    // PGM 第一行是最北（y 最大）的栅格
    const double y = kYMax - (row + 0.5) * kRes;
    for (int col = 0; col < width; ++col) {
      const double x = kXMin + (col + 0.5) * kRes;
      unsigned char v = kFree;
      if (std::fabs(x) >= kHallX - kRes / 2 || std::fabs(y) >= kHallY - kRes / 2) {
        v = kOccupied;
      } else {
        for (const auto & ob : kObstacles) {
          if ((x - ob.x) * (x - ob.x) + (y - ob.y) * (y - ob.y) <= ob.r * ob.r) {
            v = kOccupied;
            break;
          }
        }
      }
      data[static_cast<size_t>(row) * width + col] = v;
    }
  }

  const std::string pgm_path = out_dir + "/corridor.pgm";
  const std::string yaml_path = out_dir + "/corridor.yaml";

  if (FILE * fp = std::fopen(pgm_path.c_str(), "wb")) {
    std::fprintf(fp, "P5\n%d %d\n255\n", width, height);
    std::fwrite(data.data(), 1, data.size(), fp);
    std::fclose(fp);
  } else {
    std::fprintf(stderr, "无法写入 %s\n", pgm_path.c_str());
    return 1;
  }

  if (FILE * fp = std::fopen(yaml_path.c_str(), "w")) {
    std::fprintf(fp, "image: corridor.pgm\n");
    std::fprintf(fp, "mode: trinary\n");
    std::fprintf(fp, "resolution: %.2f\n", kRes);
    std::fprintf(fp, "origin: [%.2f, %.2f, 0.0]\n", kXMin, kYMin);
    std::fprintf(fp, "negate: 0\n");
    std::fprintf(fp, "occupied_thresh: 0.65\n");
    std::fprintf(fp, "free_thresh: 0.196\n");
    std::fclose(fp);
  } else {
    std::fprintf(stderr, "无法写入 %s\n", yaml_path.c_str());
    return 1;
  }

  std::printf("generated %s (%dx%d px, %.2f m/px)\n", pgm_path.c_str(), width, height, kRes);
  std::printf("generated %s\n", yaml_path.c_str());
  return 0;
}

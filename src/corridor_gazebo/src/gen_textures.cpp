// corridor_gazebo/src/gen_textures.cpp
//
// 生成 4 块公告栏纹理 + Ogre material 脚本（原 gen_textures.py 的 C++ 版）。
// 输出：<share>/corridor_gazebo/models/bulletin_0{1..4}/materials/{textures,scripts}/
// 用法：ros2 run corridor_gazebo gen_textures [输出 models 目录]

#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "ament_index_cpp/get_package_share_directory.hpp"

namespace fs = std::filesystem;

namespace
{

constexpr int kW = 512;
constexpr int kH = 384;  // 4:3 对应板面 1.2 x 0.9

struct Board
{
  const char * id;
  cv::Scalar bg;
  cv::Scalar fg;
  const char * title;
  std::vector<const char *> lines;
};

const std::vector<Board> kBoards = {
  {"01", cv::Scalar(180, 80, 30), cv::Scalar(255, 255, 255), "NOTICE 01",
    {"STUDENT", "UNION", "RECRUITMENT"}},
  {"02", cv::Scalar(70, 140, 30), cv::Scalar(255, 255, 255), "NOTICE 02",
    {"LECTURE", "INFO", "Fri 19:00"}},
  {"03", cv::Scalar(20, 120, 225), cv::Scalar(20, 20, 20), "NOTICE 03",
    {"EVENT", "SIGN-UP", "Deadline Sun"}},
  {"04", cv::Scalar(40, 40, 190), cv::Scalar(255, 255, 255), "NOTICE 04",
    {"LOST &", "FOUND", "Contact office"}},
};

void putCenteredText(
  cv::Mat & img, const std::string & text, int y, double scale, const cv::Scalar & color)
{
  int baseline = 0;
  const cv::Size sz = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, 2, &baseline);
  const int x = (kW - sz.width) / 2;
  cv::putText(
    img, text, cv::Point(x, y), cv::FONT_HERSHEY_SIMPLEX, scale, color, 2, cv::LINE_AA);
}

cv::Mat drawBoard(const Board & b)
{
  cv::Mat img(kH, kW, CV_8UC3, b.bg);
  const int bw = 14;
  cv::rectangle(img, cv::Point(bw, bw), cv::Point(kW - bw, kH - bw), b.fg, bw);
  putCenteredText(img, b.title, 90, 1.60, b.fg);  // 约 64 px 字高
  cv::line(img, cv::Point(40, 120), cv::Point(kW - 40, 120), b.fg, 4);
  int y = 178;
  for (const auto * ln : b.lines) {
    putCenteredText(img, ln, y, 1.10, b.fg);  // 约 44 px 字高
    y += 58;
  }
  return img;
}

std::string materialText(const std::string & bid)
{
  return
    "material Bulletin/Board" + bid + "\n{\n  technique\n  {\n    pass\n    {\n"
    "      texture_unit\n      {\n        texture bulletin_" + bid + ".png\n"
    "      }\n    }\n  }\n}\n";
}

std::string modelConfig(const std::string & bid)
{
  return
    "<?xml version=\"1.0\"?>\n<model>\n  <name>bulletin_" + bid + "</name>\n"
    "  <version>1.0</version>\n  <sdf version=\"1.6\">model.sdf</sdf>\n"
    "  <author><name>dev</name><email>wyf@todo.todo</email></author>\n"
    "  <description>Bulletin board texture " + bid + "</description>\n</model>\n";
}

std::string modelSdf(const std::string & bid)
{
  return
    "<?xml version=\"1.0\"?>\n<sdf version=\"1.6\">\n  <model name=\"bulletin_" + bid + "\">\n"
    "    <static>true</static>\n    <link name=\"link\">\n"
    "      <pose>0 0 0 0 0 0</pose>\n      <collision name=\"collision\">\n"
    "        <geometry><box><size>1.2 0.02 0.9</size></box></geometry>\n"
    "      </collision>\n      <visual name=\"visual\">\n"
    "        <geometry><box><size>1.2 0.02 0.9</size></box></geometry>\n"
    "        <material>\n          <script>\n"
    "            <uri>model://bulletin_" + bid + "/materials/scripts</uri>\n"
    "            <uri>model://bulletin_" + bid + "/materials/textures</uri>\n"
    "            <name>Bulletin/Board" + bid + "</name>\n"
    "          </script>\n        </material>\n      </visual>\n    </link>\n  </model>\n</sdf>\n";
}

bool writeFile(const fs::path & path, const std::string & text)
{
  FILE * fp = std::fopen(path.string().c_str(), "w");
  if (!fp) {
    std::fprintf(stderr, "无法写入 %s\n", path.string().c_str());
    return false;
  }
  std::fwrite(text.data(), 1, text.size(), fp);
  std::fclose(fp);
  return true;
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string models_dir;
  if (argc > 1) {
    models_dir = argv[1];
  } else {
    models_dir = ament_index_cpp::get_package_share_directory("corridor_gazebo") + "/models";
  }

  for (const auto & b : kBoards) {
    const std::string bid(b.id);
    const fs::path mdir = fs::path(models_dir) / ("bulletin_" + bid);
    const fs::path tdir = mdir / "materials" / "textures";
    const fs::path sdir = mdir / "materials" / "scripts";
    std::error_code ec;
    fs::create_directories(tdir, ec);
    fs::create_directories(sdir, ec);

    cv::Mat img = drawBoard(b);
    const std::string png = (tdir / ("bulletin_" + bid + ".png")).string();
    if (!cv::imwrite(png, img)) {
      std::fprintf(stderr, "无法写入 %s\n", png.c_str());
      return 1;
    }
    writeFile(sdir / "bulletin.material", materialText(bid));
    writeFile(mdir / "model.config", modelConfig(bid));
    writeFile(mdir / "model.sdf", modelSdf(bid));
    std::printf("generated bulletin_%s\n", bid.c_str());
  }
  return 0;
}

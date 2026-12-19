// corridor_perception/sample_notice_detections.cpp
//
// T-0002 · AC-3 / AC-4 / AC-5 / AC-8 固定机位 40 次采样工具（C++ 版，与
// scripts/sample_notice_detections.py 行为等价）。
//
// 一条命令重跑（QA 独立执行也用这一条）：
//   ros2 run corridor_perception sample_notice_detections --out /tmp/t0002_samples
//
// 做什么：
//   * 把 corridor_robot 依次传送到 4 块公告栏正前方 2.0 m（正对板面），每块采 10 帧；
//   * 真值框 = 公告栏 1.2 x 0.9 m 四角，经「Gazebo 实际位姿 + base_footprint→camera 外参
//     + camera_info 内参」投影到像素；
//   * 判定命中：候选类型 1 的框与真值框 IoU >= 0.5；
//   * 统计：召回、误检（type=1 且 IoU<0.5）、深度反投影落域比例、公告栏中心世界 x 误差。
//
// 不做：内容识别 / OCR（T-0003）、避让（T-0004）、rosbag 与结构化落盘（T-0005）。
// 本工具不属于运行时节点，只是验收采样脚本。

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "corridor_interfaces/msg/notice_detection.hpp"
#include "gazebo_msgs/msg/model_states.hpp"
#include "gazebo_msgs/srv/set_entity_state.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace corridor_perception
{
namespace
{

namespace fs = std::filesystem;

// 公告栏真值（corridor_gazebo/worlds/corridor.world + models/bulletin_0x/model.sdf）
//   board: (notice_id, x, y, 板面法向指向走廊的符号)
struct Board
{
  const char * notice_id;
  double x;
  double y;
  double sign;
};

constexpr Board kBoards[] = {
  {"notice_01", -6.0, 1.49, -1.0},  // +y 墙，板面朝 -y
  {"notice_02", 2.0, 1.49, -1.0},
  {"notice_03", -2.0, -1.49, 1.0},  // -y 墙，板面朝 +y
  {"notice_04", 6.0, -1.49, 1.0},
};
constexpr double kBoardW = 1.2;
constexpr double kBoardH = 0.9;
constexpr double kBoardCz = 1.45;
constexpr char kRobot[] = "corridor_robot";
constexpr char kCameraFrame[] = "camera_color_optical_frame";
constexpr double kPi = 3.14159265358979323846;
constexpr size_t kMaxImages = 40;   // 待采样彩色帧缓冲
constexpr size_t kMaxDetMsgs = 4000; // 检测消息缓冲（与原脚本同）

// 帧时间戳键（sec, nanosec），顺序与 Python 里的 (sec, nanosec) 元组一致
using StampKey = std::pair<int32_t, uint32_t>;
using DetPtr = corridor_interfaces::msg::NoticeDetection::SharedPtr;

struct Box
{
  double x0 = 0.0;
  double y0 = 0.0;
  double x1 = 0.0;
  double y1 = 0.0;
};

struct Pose
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double yaw = 0.0;
};

// base_footprint → camera_color_optical_frame 外参
struct Extrinsic
{
  tf2::Vector3 t;
  tf2::Matrix3x3 R;
};

// samples.csv 的一行（数值列按原脚本的精度先格式化，保证 CSV 文本一致）
struct Row
{
  std::string board;
  int sample = 0;
  std::string stamp;
  int hit = 0;
  std::string best_iou;
  int det_type1 = 0;
  int det_type2 = 0;
  int false_pos = 0;
  std::string gt_box;
  std::string depth_m;
  std::string backproj_dist_m;
  std::string backproj_z_m;
  std::string world_x_err_m;
};

// ---------- 小工具 ----------

std::string format(const char * pattern, ...)
{
  va_list ap;
  va_start(ap, pattern);
  char buf[512];
  const int n = std::vsnprintf(buf, sizeof(buf), pattern, ap);
  va_end(ap);
  if (n < 0) {
    return std::string();
  }
  if (static_cast<size_t>(n) < sizeof(buf)) {
    return std::string(buf, static_cast<size_t>(n));
  }
  std::vector<char> big(static_cast<size_t>(n) + 1, '\0');
  va_start(ap, pattern);
  std::vsnprintf(big.data(), big.size(), pattern, ap);
  va_end(ap);
  return std::string(big.data(), static_cast<size_t>(n));
}

// 等价于 Python 的 round(v, digits) 后 str()：去掉多余的 0，但保留一位小数
std::string fmtRound(double v, int digits)
{
  std::string s = format("%.*f", digits, v);
  const size_t dot = s.find('.');
  if (dot != std::string::npos) {
    while (s.size() > dot + 2 && s.back() == '0') {
      s.pop_back();
    }
  }
  return s;
}

double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double iouPx(const Box & a, const Box & b)
{
  const double ix0 = std::max(a.x0, b.x0);
  const double iy0 = std::max(a.y0, b.y0);
  const double ix1 = std::min(a.x1, b.x1);
  const double iy1 = std::min(a.y1, b.y1);
  if (ix1 <= ix0 || iy1 <= iy0) {
    return 0.0;
  }
  const double inter = (ix1 - ix0) * (iy1 - iy0);
  const double area_a = std::max(0.0, a.x1 - a.x0) * std::max(0.0, a.y1 - a.y0);
  const double area_b = std::max(0.0, b.x1 - b.x0) * std::max(0.0, b.y1 - b.y0);
  const double uni = area_a + area_b - inter;
  return uni > 0.0 ? inter / uni : 0.0;
}

StampKey stampOf(const std_msgs::msg::Header & header)
{
  return StampKey(header.stamp.sec, header.stamp.nanosec);
}

double elapsedSince(const std::chrono::steady_clock::time_point & start)
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// CSV 字段转义：与 csv.DictWriter 的 QUOTE_MINIMAL 一致（含分隔符/引号/换行才加引号）
std::string csvField(const std::string & value)
{
  if (value.find_first_of(",\"\r\n") == std::string::npos) {
    return value;
  }
  std::string out = "\"";
  for (const char c : value) {
    if (c == '"') {
      out += "\"\"";
    } else {
      out += c;
    }
  }
  out += "\"";
  return out;
}

void writeCsvLine(std::ofstream & fh, const std::vector<std::string> & fields)
{
  for (size_t i = 0; i < fields.size(); ++i) {
    if (i > 0) {
      fh << ',';
    }
    fh << csvField(fields[i]);
  }
  fh << "\r\n";
}

void writeCsv(const std::string & path, const std::vector<Row> & rows)
{
  std::ofstream fh(path, std::ios::binary);
  if (!fh) {
    return;
  }
  static const char * kHeader[] = {
    "board", "sample", "stamp", "hit", "best_iou", "det_type1", "det_type2",
    "false_pos", "gt_box", "depth_m", "backproj_dist_m", "backproj_z_m", "world_x_err_m"};
  if (rows.empty()) {
    writeCsvLine(fh, {kHeader[0]});
    return;
  }
  writeCsvLine(fh, std::vector<std::string>(std::begin(kHeader), std::end(kHeader)));
  for (const Row & r : rows) {
    writeCsvLine(
      fh,
      {r.board, std::to_string(r.sample), r.stamp, std::to_string(r.hit), r.best_iou,
        std::to_string(r.det_type1), std::to_string(r.det_type2), std::to_string(r.false_pos),
        r.gt_box, r.depth_m, r.backproj_dist_m, r.backproj_z_m, r.world_x_err_m});
  }
}

// 首帧图落盘：正常写 PNG；写不出时退回 PPM 裸数据（与原脚本的 PIL → PPM 兜底一致）
bool saveImage(const sensor_msgs::msg::Image & img, const std::string & path)
{
  try {
    int type = 0;
    if (img.encoding == "rgb8" || img.encoding == "bgr8") {
      type = CV_8UC3;
    } else if (img.encoding == "mono8") {
      type = CV_8UC1;
    }
    if (type != 0) {
      const cv::Mat view(
        static_cast<int>(img.height), static_cast<int>(img.width), type,
        const_cast<uint8_t *>(img.data.data()), static_cast<size_t>(img.step));
      cv::Mat out;
      if (img.encoding == "rgb8") {
        cv::cvtColor(view, out, cv::COLOR_RGB2BGR);  // imwrite 按 BGR 解释输入
      } else {
        out = view;
      }
      if (cv::imwrite(path, out)) {
        return true;
      }
    }
  } catch (const std::exception &) {
    // 落 PNG 失败 → 走下面的 PPM 兜底
  }
  const size_t dot = path.rfind('.');
  const std::string ppm = (dot == std::string::npos ? path : path.substr(0, dot)) + ".ppm";
  std::ofstream fh(ppm, std::ios::binary);
  if (!fh) {
    return false;
  }
  fh << "P6\n" << img.width << ' ' << img.height << "\n255\n";
  fh.write(
    reinterpret_cast<const char *>(img.data.data()),
    static_cast<std::streamsize>(img.data.size()));
  return false;
}

}  // namespace

// ---------- 命令行参数 ----------

struct Options
{
  int samples_per_board = 10;
  double distance = 2.0;
  double settle = 1.5;
  std::string out = "/tmp/t0002_samples";
};

namespace
{

// 支持 "--name value" 与 "--name=value"；未识别参数忽略（对应 parse_known_args）
bool takeValue(
  int argc, char ** argv, int & i, const std::string & arg, const std::string & name,
  std::string & value)
{
  if (arg == name) {
    if (i + 1 >= argc) {
      return false;
    }
    value = argv[++i];
    return true;
  }
  const std::string with_eq = name + "=";
  if (arg.rfind(with_eq, 0) == 0) {
    value = arg.substr(with_eq.size());
    return true;
  }
  return false;
}

Options parseArgs(int argc, char ** argv)
{
  Options opt;
  std::string value;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (takeValue(argc, argv, i, arg, "--samples-per-board", value)) {
      opt.samples_per_board = std::stoi(value);
    } else if (takeValue(argc, argv, i, arg, "--distance", value)) {
      opt.distance = std::stod(value);
    } else if (takeValue(argc, argv, i, arg, "--settle", value)) {
      opt.settle = std::stod(value);
    } else if (takeValue(argc, argv, i, arg, "--out", value)) {
      opt.out = value;
    }
  }
  return opt;
}

}  // namespace

// ---------- 采样节点 ----------

class Sampler : public rclcpp::Node
{
public:
  Sampler()
  : Node("t0002_sampler")
  {
    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/color/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&Sampler::onImage, this, std::placeholders::_1));
    sub_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/color/camera_info", rclcpp::SensorDataQoS(),
      std::bind(&Sampler::onInfo, this, std::placeholders::_1));
    sub_det_ = this->create_subscription<corridor_interfaces::msg::NoticeDetection>(
      "/perception/notice_detections", rclcpp::QoS(10),
      std::bind(&Sampler::onDet, this, std::placeholders::_1));
    sub_models_ = this->create_subscription<gazebo_msgs::msg::ModelStates>(
      "/gazebo/model_states", rclcpp::QoS(10),
      std::bind(&Sampler::onModels, this, std::placeholders::_1));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    cli_ = this->create_client<gazebo_msgs::srv::SetEntityState>("/gazebo/set_entity_state");

    // 本工具没有外部 executor：自己持有单线程 executor，按需 spin
    executor_.add_node(this->get_node_base_interface());
  }

  // ---------- spin ----------

  void spinOnce(double timeout_sec)
  {
    executor_.spin_some(
      std::chrono::nanoseconds(static_cast<int64_t>(timeout_sec * 1e9)));
  }

  void spinFor(double seconds)
  {
    const auto end = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(seconds));
    while (std::chrono::steady_clock::now() < end) {
      spinOnce(0.02);
    }
  }

  // ---------- 回调 ----------

  void onImage(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    image_ = msg;
    const StampKey key = stampOf(msg->header);
    if (images_.find(key) == images_.end()) {
      image_order_.push_back(key);
    }
    images_[key] = msg;
    while (image_order_.size() > kMaxImages) {
      const StampKey oldest = image_order_.front();
      image_order_.pop_front();
      images_.erase(oldest);
    }
  }

  void onInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    info_ = msg;
  }

  void onDet(const corridor_interfaces::msg::NoticeDetection::SharedPtr msg)
  {
    det_msgs_.push_back(msg);
    while (det_msgs_.size() > kMaxDetMsgs) {
      det_msgs_.pop_front();
    }
  }

  void onModels(const gazebo_msgs::msg::ModelStates::SharedPtr msg)
  {
    model_states_ = msg;
  }

  // ---------- 等待就绪 ----------

  bool waitReady(double timeout = 30.0)
  {
    const auto start = std::chrono::steady_clock::now();
    while (elapsedSince(start) < timeout) {
      spinOnce(0.05);
      if (image_ && info_ && model_states_) {
        return true;
      }
    }
    return false;
  }

  bool waitForService(double timeout)
  {
    return cli_->wait_for_service(std::chrono::duration<double>(timeout));
  }

  // 等到一帧被感知节点处理过（有检测消息）的仿真时间戳。
  //
  // 只接受真实彩色帧的时间戳：心跳定时器可能用任意 now() 时间戳发布，
  // 那类消息不对应任何图像，不能当作一次采样。
  std::optional<StampKey> waitNextDetStamp(StampKey after, double timeout = 4.0)
  {
    const auto start = std::chrono::steady_clock::now();
    while (elapsedSince(start) < timeout) {
      spinOnce(0.02);
      std::optional<StampKey> found;
      for (const auto & msg : det_msgs_) {
        const StampKey s = stampOf(msg->header);
        if (s <= after) {
          continue;
        }
        if (images_.find(s) == images_.end()) {
          after = s;
          continue;
        }
        found = s;
        break;
      }
      if (found) {
        spinFor(0.12);  // 收齐同一帧的全部候选
        return found;
      }
    }
    return std::nullopt;
  }

  // 清空历史队列并返回当前最新一帧的时间戳（避免采到传送前的旧帧）
  StampKey latestDetStamp()
  {
    spinFor(0.3);
    StampKey latest{0, 0};
    for (const auto & msg : det_msgs_) {
      const StampKey s = stampOf(msg->header);
      if (s > latest) {
        latest = s;
      }
    }
    det_msgs_.clear();
    return latest;
  }

  std::optional<Pose> robotPose() const
  {
    if (!model_states_) {
      return std::nullopt;
    }
    const auto & names = model_states_->name;
    const auto it = std::find(names.begin(), names.end(), std::string(kRobot));
    if (it == names.end()) {
      return std::nullopt;
    }
    const size_t idx = static_cast<size_t>(std::distance(names.begin(), it));
    const auto & p = model_states_->pose[idx];
    return Pose{p.position.x, p.position.y, p.position.z, yawFromQuat(p.orientation)};
  }

  bool teleport(double x, double y, double yaw, double z = 0.05)
  {
    auto req = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
    req->state.name = kRobot;
    req->state.pose.position.x = x;
    req->state.pose.position.y = y;
    req->state.pose.position.z = z;
    req->state.pose.orientation.z = std::sin(yaw / 2.0);
    req->state.pose.orientation.w = std::cos(yaw / 2.0);
    req->state.reference_frame = "world";

    auto future = cli_->async_send_request(req);
    const auto start = std::chrono::steady_clock::now();
    while (elapsedSince(start) < 10.0 &&
      future.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
    {
      spinOnce(0.05);
    }
    if (future.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return false;
    }
    auto res = future.get();
    return res != nullptr && res->success;
  }

  Extrinsic cameraExtrinsic(double timeout = 10.0)
  {
    const auto start = std::chrono::steady_clock::now();
    while (elapsedSince(start) < timeout) {
      if (tf_buffer_->canTransform("base_footprint", kCameraFrame, tf2::TimePointZero)) {
        try {
          const auto tr = tf_buffer_->lookupTransform(
            "base_footprint", kCameraFrame, tf2::TimePointZero);
          tf2::Quaternion q;
          tf2::fromMsg(tr.transform.rotation, q);
          Extrinsic ext;
          ext.t = tf2::Vector3(
            tr.transform.translation.x, tr.transform.translation.y,
            tr.transform.translation.z);
          ext.R = tf2::Matrix3x3(q);
          return ext;
        } catch (const tf2::TransformException &) {
          // 与 Python 版一致：查询失败就继续 spin 重试
        }
      }
      spinOnce(0.1);
    }
    throw std::runtime_error("TF base_footprint->camera_color_optical_frame 不可用");
  }

  // 公告栏四角(世界) → 相机像素框；返回 (bbox, 每点平均深度) 或空
  std::optional<std::pair<Box, double>> projectBoard(
    const Board & board, const Pose & pose, const Extrinsic & ext) const
  {
    const double bx = board.x;
    const double by = board.y;
    const double sign = board.sign;
    const double face_y = by + sign * 0.01;  // 板面（朝走廊一侧）
    const double corners[4][3] = {
      {bx - kBoardW / 2.0, face_y, kBoardCz - kBoardH / 2.0},
      {bx + kBoardW / 2.0, face_y, kBoardCz - kBoardH / 2.0},
      {bx + kBoardW / 2.0, face_y, kBoardCz + kBoardH / 2.0},
      {bx - kBoardW / 2.0, face_y, kBoardCz + kBoardH / 2.0},
    };
    const double fx = info_->k[0];
    const double fy = info_->k[4];
    const double cx = info_->k[2];
    const double cy = info_->k[5];

    double us[4] = {0.0, 0.0, 0.0, 0.0};
    double vs[4] = {0.0, 0.0, 0.0, 0.0};
    double zs[4] = {0.0, 0.0, 0.0, 0.0};
    for (int i = 0; i < 4; ++i) {
      const double dx = corners[i][0] - pose.x;
      const double dy = corners[i][1] - pose.y;
      const double dz = corners[i][2] - pose.z;
      const double bxp = std::cos(pose.yaw) * dx + std::sin(pose.yaw) * dy;
      const double byp = -std::sin(pose.yaw) * dx + std::cos(pose.yaw) * dy;
      const double bzp = dz;
      const tf2::Vector3 v(bxp - ext.t.x(), byp - ext.t.y(), bzp - ext.t.z());
      const tf2::Vector3 pc = ext.R.transpose() * v;
      if (pc.z() <= 0.05) {
        return std::nullopt;
      }
      us[i] = fx * pc.x() / pc.z() + cx;
      vs[i] = fy * pc.y() / pc.z() + cy;
      zs[i] = pc.z();
    }

    const double w = static_cast<double>(info_->width);
    const double h = static_cast<double>(info_->height);
    Box box;
    box.x0 = std::max(0.0, *std::min_element(us, us + 4));
    box.y0 = std::max(0.0, *std::min_element(vs, vs + 4));
    box.x1 = std::min(w - 1.0, *std::max_element(us, us + 4));
    box.y1 = std::min(h - 1.0, *std::max_element(vs, vs + 4));
    return std::make_pair(box, (zs[0] + zs[1] + zs[2] + zs[3]) / 4.0);
  }

  // 候选框中心 + depth_m 反投影到世界系；返回 (点, 相机原点)
  std::pair<std::array<double, 3>, std::array<double, 3>> backproject(
    const corridor_interfaces::msg::NoticeDetection & det, const Pose & pose,
    const Extrinsic & ext) const
  {
    const double w = static_cast<double>(info_->width);
    const double h = static_cast<double>(info_->height);
    const double u = 0.5 * (det.bbox_norm[0] + det.bbox_norm[2]) * w;
    const double v = 0.5 * (det.bbox_norm[1] + det.bbox_norm[3]) * h;
    const double z = static_cast<double>(det.depth_m);
    const double fx = info_->k[0];
    const double fy = info_->k[4];
    const double cx = info_->k[2];
    const double cy = info_->k[5];
    const tf2::Vector3 pc((u - cx) / fx * z, (v - cy) / fy * z, z);
    tf2::Vector3 pb = ext.R * pc;
    pb += ext.t;
    const double wx = pose.x + std::cos(pose.yaw) * pb.x() - std::sin(pose.yaw) * pb.y();
    const double wy = pose.y + std::sin(pose.yaw) * pb.x() + std::cos(pose.yaw) * pb.y();
    const double wz = pose.z + pb.z();
    const std::array<double, 3> world{wx, wy, wz};
    const std::array<double, 3> cam{
      pose.x + std::cos(pose.yaw) * ext.t.x() - std::sin(pose.yaw) * ext.t.y(),
      pose.y + std::sin(pose.yaw) * ext.t.x() + std::cos(pose.yaw) * ext.t.y(),
      pose.z + ext.t.z()};
    return std::make_pair(world, cam);
  }

  // ---------- 主流程 ----------

  int run(const Options & opt, const Extrinsic & ext)
  {
    std::vector<Row> rows;
    size_t proj_total = 0;
    size_t proj_ok = 0;
    bool frame_ok = true;
    StampKey last_stamp{0, 0};

    for (const Board & board : kBoards) {
      const std::string notice_id = board.notice_id;
      const double bx = board.x;
      const double by = board.y;
      const double sign = board.sign;
      const double yaw = (sign < 0.0) ? (kPi / 2.0) : (-kPi / 2.0);  // 朝向板面
      const double ty = by + sign * opt.distance;
      if (!teleport(bx, ty, yaw)) {
        RCLCPP_WARN(get_logger(), "传送失败：%s", notice_id.c_str());
        frame_ok = false;
        continue;
      }
      spinFor(opt.settle);
      last_stamp = latestDetStamp();

      for (int k = 0; k < opt.samples_per_board; ++k) {
        // 只采「感知节点实际处理过的帧」，避免把被同步逻辑丢掉的帧算成漏检
        const auto stamp = waitNextDetStamp(last_stamp);
        if (!stamp) {
          RCLCPP_WARN(get_logger(), "%s #%d 等待检测消息超时", notice_id.c_str(), k);
          frame_ok = false;
          continue;
        }
        last_stamp = *stamp;
        const auto img_it = images_.find(*stamp);
        const sensor_msgs::msg::Image::SharedPtr img =
          (img_it == images_.end()) ? nullptr : img_it->second;

        const auto pose = robotPose();
        std::optional<std::pair<Box, double>> gt;
        if (pose) {
          gt = projectBoard(board, *pose, ext);
        }
        if (!gt) {
          RCLCPP_WARN(get_logger(), "%s #%d 真值投影失败", notice_id.c_str(), k);
          continue;
        }
        const Box gt_box = gt->first;
        if (k == 0 && img) {
          saveImage(*img, (fs::path(opt.out) / (notice_id + ".png")).string());
        }

        std::vector<DetPtr> dets;
        for (const auto & msg : det_msgs_) {
          if (stampOf(msg->header) == *stamp) {
            dets.push_back(msg);
          }
        }
        for (const auto & msg : dets) {
          if (msg->header.frame_id != kCameraFrame) {
            frame_ok = false;
          }
        }

        std::vector<DetPtr> type1;
        std::vector<DetPtr> type2;
        for (const auto & msg : dets) {
          if (msg->candidate_type == 1) {
            type1.push_back(msg);
          } else if (msg->candidate_type == 2) {
            type2.push_back(msg);
          }
        }

        double best_iou = 0.0;
        DetPtr best_det;
        std::vector<Box> boxes;
        const double w = static_cast<double>(info_->width);
        const double h = static_cast<double>(info_->height);
        for (const auto & msg : type1) {
          const Box box{
            msg->bbox_norm[0] * w, msg->bbox_norm[1] * h,
            msg->bbox_norm[2] * w, msg->bbox_norm[3] * h};
          boxes.push_back(box);
          const double v = iouPx(box, gt_box);
          if (v > best_iou) {
            best_iou = v;
            best_det = msg;
          }
        }

        int fp = 0;
        for (const auto & box : boxes) {
          if (iouPx(box, gt_box) < 0.5) {
            fp++;
          }
        }
        const bool hit = best_iou >= 0.5;

        std::optional<std::array<double, 3>> p_world;
        double d_cam = -1.0;
        if (best_det && static_cast<double>(best_det->depth_m) > 0.0) {
          const auto bp = backproject(*best_det, *pose, ext);
          p_world = bp.first;
          const auto & cam = bp.second;
          d_cam = std::sqrt(
            std::pow((*p_world)[0] - cam[0], 2.0) +
            std::pow((*p_world)[1] - cam[1], 2.0) +
            std::pow((*p_world)[2] - cam[2], 2.0));
          proj_total++;
          if (0.5 <= d_cam && d_cam <= 4.0 && 0.85 <= (*p_world)[2] && (*p_world)[2] <= 2.05) {
            proj_ok++;
          }
        }

        Row row;
        row.board = notice_id;
        row.sample = k;
        row.stamp = format("%.3f", static_cast<double>(stamp->first) + stamp->second * 1e-9);
        row.hit = hit ? 1 : 0;
        row.best_iou = fmtRound(best_iou, 4);
        row.det_type1 = static_cast<int>(type1.size());
        row.det_type2 = static_cast<int>(type2.size());
        row.false_pos = fp;
        row.gt_box = format(
          "[%.0f,%.0f,%.0f,%.0f]", gt_box.x0, gt_box.y0, gt_box.x1, gt_box.y1);
        row.depth_m = best_det ? fmtRound(static_cast<double>(best_det->depth_m), 3) : "-1.0";
        row.backproj_dist_m = fmtRound(d_cam, 3);
        row.backproj_z_m = p_world ? fmtRound((*p_world)[2], 3) : "-1.0";
        row.world_x_err_m = p_world ? fmtRound(std::fabs((*p_world)[0] - bx), 3) : "-1.0";
        rows.push_back(row);
      }
    }

    // ---------- 汇总 ----------
    const size_t total = rows.size();
    size_t hits = 0;
    double fp_sum = 0.0;
    int fp_max = 0;
    double x_err_max = -1.0;
    for (const Row & row : rows) {
      hits += static_cast<size_t>(row.hit);
      fp_sum += static_cast<double>(row.false_pos);
      fp_max = std::max(fp_max, row.false_pos);
      const double x_err = std::stod(row.world_x_err_m);
      if (x_err >= 0.0 && x_err > x_err_max) {
        x_err_max = x_err;
      }
    }
    const double recall = total ? static_cast<double>(hits) / static_cast<double>(total) : 0.0;
    const double fp_avg = total ? fp_sum / static_cast<double>(total) : 0.0;
    const double proj_ratio =
      proj_total ? static_cast<double>(proj_ok) / static_cast<double>(proj_total) : 0.0;

    writeCsv((fs::path(opt.out) / "samples.csv").string(), rows);

    const bool recall_pass = hits >= 36;
    const bool fp_pass = fp_avg <= 0.5 && fp_max <= 1;
    const bool proj_pass = proj_ratio >= 0.9;
    const bool x_pass = 0.0 <= x_err_max && x_err_max <= 0.35;

    const std::vector<std::string> lines{
      format("T-0002 固定机位采样结果（%d 帧）", static_cast<int>(total)),
      format(
        "recall_hits=%d/%d (%.1f%%) 判定线 >= 36/40 (90%%)",
        static_cast<int>(hits), static_cast<int>(total), 100.0 * recall),
      format(
        "false_positive_per_frame_avg=%.2f (<=0.5)  max=%d (<=1)", fp_avg, fp_max),
      format(
        "backproject_in_range=%d/%d (%.1f%%) 判定线 >=90%%",
        static_cast<int>(proj_ok), static_cast<int>(proj_total), 100.0 * proj_ratio),
      format("world_x_err_max=%.3f m 判定线 <=0.35 m", x_err_max),
      format("frame_id_all_frozen=%s", frame_ok ? "yes" : "NO"),
      "",
      format(
        "recall_pass=%s fp_pass=%s proj_pass=%s x_pass=%s",
        recall_pass ? "True" : "False", fp_pass ? "True" : "False",
        proj_pass ? "True" : "False", x_pass ? "True" : "False"),
    };

    std::string summary;
    for (size_t i = 0; i < lines.size(); ++i) {
      if (i > 0) {
        summary += "\n";
      }
      summary += lines[i];
    }

    std::cout << "\n===== SUMMARY =====\n" << summary << "\n===================" << std::endl;
    std::ofstream summary_fh((fs::path(opt.out) / "summary.txt").string());
    summary_fh << summary << "\n";
    RCLCPP_INFO(get_logger(), "结果已写入 %s（samples.csv / summary.txt / 4 张首帧图）", opt.out.c_str());
    return 0;
  }

private:
  sensor_msgs::msg::Image::SharedPtr image_;
  sensor_msgs::msg::CameraInfo::SharedPtr info_;
  gazebo_msgs::msg::ModelStates::SharedPtr model_states_;
  std::map<StampKey, sensor_msgs::msg::Image::SharedPtr> images_;
  std::deque<StampKey> image_order_;
  std::deque<DetPtr> det_msgs_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<corridor_interfaces::msg::NoticeDetection>::SharedPtr sub_det_;
  rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr sub_models_;
  rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedPtr cli_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::executors::SingleThreadedExecutor executor_;
};

}  // namespace corridor_perception

int main(int argc, char ** argv)
{
  corridor_perception::Options opt;
  try {
    opt = corridor_perception::parseArgs(argc, argv);
  } catch (const std::exception & exc) {
    std::fprintf(stderr, "参数解析失败：%s\n", exc.what());
    return 1;
  }

  std::error_code ec;
  std::filesystem::create_directories(opt.out, ec);
  if (ec) {
    std::fprintf(stderr, "无法创建输出目录 %s：%s\n", opt.out.c_str(), ec.message().c_str());
    return 1;
  }

  rclcpp::init(argc, argv);
  auto node = std::make_shared<corridor_perception::Sampler>();
  int rc = 0;
  try {
    if (!node->waitReady()) {
      RCLCPP_ERROR(
        node->get_logger(),
        "话题未就绪（/camera/color/image_raw、camera_info 或 model_states 缺失）");
      rc = 2;
    } else if (!node->waitForService(10.0)) {
      RCLCPP_ERROR(node->get_logger(), "/gazebo/set_entity_state 不可用");
      rc = 2;
    } else {
      const corridor_perception::Extrinsic ext = node->cameraExtrinsic();
      RCLCPP_INFO(
        node->get_logger(), "camera extrinsic(base_footprint->camera) t=(%.3f, %.3f, %.3f)",
        ext.t.x(), ext.t.y(), ext.t.z());
      rc = node->run(opt, ext);
    }
  } catch (const std::exception & exc) {
    RCLCPP_ERROR(node->get_logger(), "%s", exc.what());
    rc = 1;
  }

  node.reset();
  rclcpp::shutdown();
  return rc;
}

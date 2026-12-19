// corridor_perception/notice_detection_node.cpp
//
// T-0002 · 阶段 2：多模态近似时间同步 + 公告栏候选区域检测。
//
// 职责（只做任务卡允许范围内的事）：
//   1. 把 /camera/color/image_raw 与 /camera/depth/image_raw 按时间戳配对，
//      |dt| <= sync.max_dt_ms（默认 50 ms，D-018 冻结基线）视为同帧；
//      超差帧打 `state=dropped` 日志，且每帧只打一条，供 QA 计数核对。
//   2. 在彩色图上按 4 块公告栏的主色 + 深度反算物理尺寸，输出候选框，
//      字段严格按 docs/INTERFACES.md §2 的 NoticeDetection。
//   3. 本帧无候选时按 >=5 Hz 发一条 heartbeat（candidate_type=0，D-028），
//      保证话题连续频率（AC-1）与最大空档（AC-6）。
//
// 不做：内容识别 / OCR（T-0003）、世界坐标 Marker（T-0003）、避让（T-0004）、
//       rosbag 与结构化落盘（T-0005）。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "corridor_interfaces/msg/notice_detection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace corridor_perception
{
namespace
{

constexpr int kCell = 4;          // 低分辨率网格边长（像素）
constexpr int kSample = 2;        // 网格内采样步长（像素），4x4 网格取 4 个样本
constexpr size_t kMaxBuffer = 30; // RGB / Depth 待配对缓冲上限
constexpr int kMaxDetections = 8; // 单帧最多发布候选数
constexpr double kMinDepth = 0.05;
constexpr double kMaxDepth = 10.0;

// 颜色粗分类（HSV 阈值，对亮度整体缩放不敏感）
enum ColorClass : uint8_t
{
  CLS_NONE = 0,
  CLS_BLUE = 1,      // 公告栏 01 (30, 80, 180)
  CLS_GREEN = 2,     // 公告栏 02 (30, 140, 70) / 指示标识 / 绿植
  CLS_ORANGE = 3,    // 公告栏 03 (225, 120, 20)
  CLS_RED = 4,       // 公告栏 04 (190, 40, 40) / 行人躯干
  CLS_LIGHTBLUE = 5  // 窗户 (153, 191, 242)
};

struct StampedImage
{
  rclcpp::Time stamp;
  sensor_msgs::msg::Image::ConstSharedPtr msg;
};

struct Blob
{
  uint8_t cls = CLS_NONE;
  int x0 = 0;
  int y0 = 0;
  int x1 = 0;
  int y1 = 0;
  int cells = 0;
};

struct Candidate
{
  uint8_t cls = CLS_NONE;
  uint8_t type = 2;
  int x0 = 0;
  int y0 = 0;
  int x1 = 0;
  int y1 = 0;
  double fill = 0.0;
  double depth_m = -1.0;
  double width_m = -1.0;
  double height_m = -1.0;
  double confidence = 0.0;
};

inline uint8_t classifyRgb(uint8_t r8, uint8_t g8, uint8_t b8)
{
  const float r = static_cast<float>(r8) / 255.0f;
  const float g = static_cast<float>(g8) / 255.0f;
  const float b = static_cast<float>(b8) / 255.0f;
  const float mx = std::max(std::max(r, g), b);
  const float mn = std::min(std::min(r, g), b);
  const float d = mx - mn;
  const float v = mx;
  if (d < 1e-6f || v < 0.12f) {
    return CLS_NONE;
  }
  const float s = d / mx;
  float h;
  if (mx == r) {
    h = 60.0f * std::fmod((g - b) / d, 6.0f);
  } else if (mx == g) {
    h = 60.0f * ((b - r) / d + 2.0f);
  } else {
    h = 60.0f * ((r - g) / d + 4.0f);
  }
  if (h < 0.0f) {
    h += 360.0f;
  }

  if (h >= 180.0f && h <= 235.0f && s >= 0.55f && v >= 0.20f) {
    return CLS_BLUE;
  }
  if (h >= 180.0f && h <= 235.0f && s >= 0.12f && s < 0.55f && v >= 0.50f) {
    return CLS_LIGHTBLUE;
  }
  if (h >= 105.0f && h <= 170.0f && s >= 0.40f && v >= 0.18f) {
    return CLS_GREEN;
  }
  if (h >= 12.0f && h <= 50.0f && s >= 0.45f && v >= 0.28f) {
    return CLS_ORANGE;
  }
  if ((h >= 340.0f || h <= 10.0f) && s >= 0.45f && v >= 0.18f) {
    return CLS_RED;
  }
  return CLS_NONE;
}

const char * clsName(uint8_t cls)
{
  switch (cls) {
    case CLS_BLUE: return "blue";
    case CLS_GREEN: return "green";
    case CLS_ORANGE: return "orange";
    case CLS_RED: return "red";
    case CLS_LIGHTBLUE: return "lightblue";
    default: return "none";
  }
}

}  // namespace

class NoticeDetectionNode : public rclcpp::Node
{
public:
  NoticeDetectionNode()
  : Node("notice_detection")
  {
    max_dt_ms_ = this->declare_parameter<double>("sync.max_dt_ms", 50.0);

    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(5);
    pub_ = this->create_publisher<corridor_interfaces::msg::NoticeDetection>(
      "/perception/notice_detections",
      rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    // 可视化专用（D-029）：彩色图上画检测框，供 RViz Image 显示；不参与 AC 判定
    pub_debug_ = this->create_publisher<sensor_msgs::msg::Image>(
      "/perception/debug_image", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

    sub_color_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/color/image_raw", sensor_qos,
      std::bind(&NoticeDetectionNode::onColor, this, std::placeholders::_1));
    sub_depth_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/depth/image_raw", sensor_qos,
      std::bind(&NoticeDetectionNode::onDepth, this, std::placeholders::_1));
    sub_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/color/camera_info", sensor_qos,
      std::bind(&NoticeDetectionNode::onInfo, this, std::placeholders::_1));
    sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", sensor_qos,
      std::bind(&NoticeDetectionNode::onScan, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&NoticeDetectionNode::onTimer, this));

    RCLCPP_INFO(
      get_logger(), "[perception] config node=%s sync.max_dt_ms=%.1f",
      get_name(), max_dt_ms_);
  }

private:
  // ---------- 订阅回调 ----------

  void onInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    fx_ = msg->k[0];
    fy_ = msg->k[4];
    cx_ = msg->k[2];
    cy_ = msg->k[5];
    if (!have_info_) {
      have_info_ = true;
      RCLCPP_INFO(
        get_logger(), "[perception] camera_info fx=%.3f fy=%.3f cx=%.3f cy=%.3f",
        fx_, fy_, cx_, cy_);
    }
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    // 前向 ±15° 扇区内的最小有效距离；无有效值则发布 -1.0
    const double step = msg->angle_increment;
    const int window = (step > 1e-6) ? static_cast<int>(std::lround(0.2618 / step)) : 12;
    double best = std::numeric_limits<double>::infinity();
    for (int k = -window; k <= window; ++k) {
      int idx = k;
      if (idx < 0) {
        idx += static_cast<int>(msg->ranges.size());
      }
      if (idx < 0 || idx >= static_cast<int>(msg->ranges.size())) {
        continue;
      }
      const float r = msg->ranges[static_cast<size_t>(idx)];
      if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max && r < best) {
        best = r;
      }
    }
    scan_range_ = std::isfinite(best) ? best : -1.0;
  }

  void onColor(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!have_info_) {
      return;
    }
    rgb_buf_.push_back({rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type()), msg});
    trimBuffers();
    tryMatch();
  }

  void onDepth(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    depth_buf_.push_back({rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type()), msg});
    trimBuffers();
    tryMatch();
  }

  void trimBuffers()
  {
    while (rgb_buf_.size() > kMaxBuffer) {
      rgb_buf_.pop_front();
    }
    while (depth_buf_.size() > kMaxBuffer) {
      depth_buf_.pop_front();
    }
  }

  // ---------- 时间同步 ----------

  static double dtMs(const rclcpp::Time & a, const rclcpp::Time & b)
  {
    return std::fabs((a - b).seconds()) * 1000.0;
  }

  void tryMatch()
  {
    while (!rgb_buf_.empty()) {
      const auto & front = rgb_buf_.front();

      int best = -1;
      double best_dt = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < depth_buf_.size(); ++i) {
        const double dt = dtMs(depth_buf_[i].stamp, front.stamp);
        if (dt < best_dt) {
          best_dt = dt;
          best = static_cast<int>(i);
        }
      }

      if (best >= 0 && best_dt <= max_dt_ms_) {
        auto rgb = front.msg;
        auto depth = depth_buf_[static_cast<size_t>(best)].msg;
        depth_buf_.erase(depth_buf_.begin() + best);
        rgb_buf_.pop_front();
        processPair(rgb, depth, best_dt);
        continue;
      }

      // 最近深度帧已经比本 RGB 帧晚出一个阈值窗口 → 后续帧只会更晚，丢弃本帧
      if (best >= 0 && (depth_buf_[static_cast<size_t>(best)].stamp - front.stamp).seconds() * 1000.0 >
        max_dt_ms_)
      {
        const rclcpp::Time drop_stamp = front.stamp;
        rgb_buf_.pop_front();
        frame_seq_++;
        dropped_count_++;
        logDropped(drop_stamp, best_dt);
        continue;
      }
      break;  // 等更多深度帧
    }
  }

  void logDropped(const rclcpp::Time & stamp, double dt_ms)
  {
    RCLCPP_WARN(
      get_logger(), "[sync] frame=%06llu stamp=%.3f dt_ms=%.3f state=dropped",
      static_cast<unsigned long long>(frame_seq_), stamp.seconds(), dt_ms);
  }

  void onTimer()
  {
    const rclcpp::Time now = this->now();

    // 超时未配对的 RGB 帧（阈值 3 倍 max_dt）判 dropped，避免静默丢弃
    const double timeout_s = std::max(3.0 * max_dt_ms_ / 1000.0, 0.15);
    while (!rgb_buf_.empty() && (now - rgb_buf_.front().stamp).seconds() > timeout_s) {
      const rclcpp::Time drop_stamp = rgb_buf_.front().stamp;
      double best_dt = -1.0;
      double best = std::numeric_limits<double>::infinity();
      for (const auto & d : depth_buf_) {
        const double dt = dtMs(d.stamp, drop_stamp);
        if (dt < best) {
          best = dt;
        }
      }
      if (std::isfinite(best)) {
        best_dt = best;
      }
      rgb_buf_.pop_front();
      frame_seq_++;
      dropped_count_++;
      logDropped(drop_stamp, best_dt);
    }

    // 心跳：本帧无候选或相机断流时仍保持话题 >=5 Hz
    if ((now - last_pub_stamp_).seconds() > 0.2) {
      publishHeartbeat(now);
    }

    if ((now - last_summary_stamp_).seconds() >= 1.0) {
      last_summary_stamp_ = now;
      RCLCPP_INFO(
        get_logger(),
        "[sync-summary] aligned=%llu dropped=%llu p95_dt_ms=%.3f max_dt_ms=%.1f "
        "det_frames=%llu det_msgs=%llu max_gap_s=%.3f",
        static_cast<unsigned long long>(aligned_count_),
        static_cast<unsigned long long>(dropped_count_),
        percentile95(), max_dt_ms_,
        static_cast<unsigned long long>(frames_with_det_),
        static_cast<unsigned long long>(det_msgs_total_), max_gap_s_);
    }
  }

  void notePublish(const rclcpp::Time & stamp)
  {
    const double gap = (stamp - last_pub_stamp_).seconds();
    if (gap > max_gap_s_) {
      max_gap_s_ = gap;
    }
    last_pub_stamp_ = stamp;
  }

  double percentile95() const
  {
    if (dt_all_.empty()) {
      return 0.0;
    }
    std::vector<double> tmp = dt_all_;
    const size_t k = static_cast<size_t>(std::ceil(0.95 * static_cast<double>(tmp.size()))) - 1;
    std::nth_element(tmp.begin(), tmp.begin() + static_cast<long>(k), tmp.end());
    return tmp[k];
  }

  // ---------- 配对帧处理 ----------

  void processPair(
    const sensor_msgs::msg::Image::ConstSharedPtr & rgb,
    const sensor_msgs::msg::Image::ConstSharedPtr & depth,
    double dt_ms)
  {
    frame_seq_++;
    aligned_count_++;
    dt_all_.push_back(dt_ms);

    std::vector<Candidate> cands = detect(*rgb, *depth);

    size_t n_board = 0;
    for (const auto & c : cands) {
      if (c.type == 1) {
        n_board++;
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "[sync] frame=%06llu stamp=%.3f dt_ms=%.3f state=aligned dets=%zu boards=%zu",
      static_cast<unsigned long long>(frame_seq_),
      rclcpp::Time(rgb->header.stamp, get_clock()->get_clock_type()).seconds(),
      dt_ms, cands.size(), n_board);

    if (cands.empty()) {
      publishHeartbeat(rclcpp::Time(rgb->header.stamp, get_clock()->get_clock_type()));
      return;
    }

    for (size_t i = 0; i < cands.size(); ++i) {
      corridor_interfaces::msg::NoticeDetection msg;
      msg.header.stamp = rgb->header.stamp;
      msg.header.frame_id = "camera_color_optical_frame";
      msg.detection_id = makeDetectionId(i);
      msg.candidate_type = cands[i].type;
      msg.bbox_norm = {
        static_cast<float>(cands[i].x0) / static_cast<float>(rgb->width),
        static_cast<float>(cands[i].y0) / static_cast<float>(rgb->height),
        static_cast<float>(cands[i].x1) / static_cast<float>(rgb->width),
        static_cast<float>(cands[i].y1) / static_cast<float>(rgb->height)};
      msg.depth_m = static_cast<float>(cands[i].depth_m);
      msg.range_m = static_cast<float>(scan_range_);
      msg.confidence = static_cast<float>(cands[i].confidence);
      pub_->publish(msg);
      det_msgs_total_++;
    }
    if (n_board > 0) {
      frames_with_det_++;
    }
    publishDebugImage(*rgb, cands);
    notePublish(rclcpp::Time(rgb->header.stamp, get_clock()->get_clock_type()));
  }

  std::string makeDetectionId(size_t idx) const
  {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "f%06llu_d%02zu",
      static_cast<unsigned long long>(frame_seq_), idx);
    return std::string(buf);
  }

  void publishHeartbeat(const rclcpp::Time & stamp)
  {
    corridor_interfaces::msg::NoticeDetection msg;
    msg.header.stamp.sec = static_cast<int32_t>(stamp.seconds());
    msg.header.stamp.nanosec = static_cast<uint32_t>(
      (stamp.seconds() - static_cast<double>(msg.header.stamp.sec)) * 1e9);
    msg.header.frame_id = "camera_color_optical_frame";
    msg.detection_id = makeDetectionId(99) + "_heartbeat";
    msg.candidate_type = 0;
    msg.bbox_norm = {0.0f, 0.0f, 0.0f, 0.0f};
    msg.depth_m = -1.0f;
    msg.range_m = static_cast<float>(scan_range_);
    msg.confidence = 0.0f;
    pub_->publish(msg);
    notePublish(stamp);
  }

  // 可视化：把候选框画到彩色图上，10 Hz 封顶，仅在本帧有候选时发布
  // 无订阅者（headless QA/正常启动无人看 RViz）时直接返回：避免每帧 0.92 MB
  // 的图像拷贝与 DDS 序列化，这类无用负载会挤占彩色/深度图像链路（AC-7）。
  void publishDebugImage(
    const sensor_msgs::msg::Image & rgb, const std::vector<Candidate> & cands)
  {
    if (pub_debug_->get_subscription_count() == 0 && pub_debug_->get_intra_process_subscription_count() == 0) {
      return;
    }
    const rclcpp::Time stamp(rgb.header.stamp, get_clock()->get_clock_type());
    if (last_debug_stamp_.nanoseconds() > 0 && (stamp - last_debug_stamp_).seconds() < 0.1) {
      return;
    }
    if (rgb.encoding != "rgb8" && rgb.encoding != "bgr8") {
      return;
    }
    last_debug_stamp_ = stamp;

    sensor_msgs::msg::Image out = rgb;
    const bool bgr = (rgb.encoding == "bgr8");
    for (const auto & c : cands) {
      if (c.type == 1) {
        drawRect(out, c.x0, c.y0, c.x1, c.y1, bgr ? 0 : 255, 0, bgr ? 255 : 0);  // 红
      } else {
        drawRect(out, c.x0, c.y0, c.x1, c.y1, bgr ? 0 : 255, 255, bgr ? 255 : 0);  // 黄
      }
    }
    pub_debug_->publish(out);
  }

  static void drawRect(
    sensor_msgs::msg::Image & img, int x0, int y0, int x1, int y1,
    uint8_t r, uint8_t g, uint8_t b)
  {
    const int t = 3;
    const int w = static_cast<int>(img.width);
    const int h = static_cast<int>(img.height);
    auto put = [&](int x, int y) {
        if (x < 0 || y < 0 || x >= w || y >= h) {
          return;
        }
        uint8_t * p = img.data.data() + static_cast<size_t>(y) * img.step + static_cast<size_t>(x) * 3;
        p[0] = r;
        p[1] = g;
        p[2] = b;
      };
    for (int k = 0; k < t; ++k) {
      for (int x = x0; x <= x1; ++x) {
        put(x, y0 + k);
        put(x, y1 - k);
      }
      for (int y = y0; y <= y1; ++y) {
        put(x0 + k, y);
        put(x1 - k, y);
      }
    }
  }

  // ---------- 检测 ----------

  double depthAt(const sensor_msgs::msg::Image & img, int x, int y) const
  {
    const int w = static_cast<int>(img.width);
    const int h = static_cast<int>(img.height);
    const int px0 = std::min(std::max(x, 0), w - 1);
    const int py0 = std::min(std::max(y, 0), h - 1);
    double v = -1.0;
    if (img.encoding == "32FC1") {
      const auto * row = reinterpret_cast<const float *>(img.data.data() + py0 * img.step);
      const float d = row[px0];
      if (std::isfinite(d)) {
        v = d;
      }
    } else if (img.encoding == "16UC1" || img.encoding == "mono16") {
      const auto * row = reinterpret_cast<const uint16_t *>(img.data.data() + py0 * img.step);
      v = static_cast<double>(row[px0]) / 1000.0;
    }
    if (v < kMinDepth || v > kMaxDepth) {
      return -1.0;
    }
    return v;
  }

  double medianDepth(
    const sensor_msgs::msg::Image & depth, int x0, int y0, int x1, int y1) const
  {
    const int w = x1 - x0;
    const int h = y1 - y0;
    const int sx0 = x0 + static_cast<int>(w * 0.25);
    const int sx1 = x0 + static_cast<int>(w * 0.75);
    const int sy0 = y0 + static_cast<int>(h * 0.25);
    const int sy1 = y0 + static_cast<int>(h * 0.75);
    std::vector<double> vals;
    vals.reserve(1024);
    for (int y = sy0; y < sy1; y += kCell) {
      for (int x = sx0; x < sx1; x += kCell) {
        const double d = depthAt(depth, x, y);
        if (d > 0.0) {
          vals.push_back(d);
        }
      }
    }
    if (vals.empty()) {
      return -1.0;
    }
    const size_t mid = vals.size() / 2;
    std::nth_element(vals.begin(), vals.begin() + static_cast<long>(mid), vals.end());
    return vals[mid];
  }

  std::vector<Candidate> detect(
    const sensor_msgs::msg::Image & rgb, const sensor_msgs::msg::Image & depth)
  {
    std::vector<Candidate> out;
    if (rgb.width < 64 || rgb.height < 48 || rgb.data.empty() || rgb.step == 0) {
      return out;
    }
    const int w = static_cast<int>(rgb.width);
    const int h = static_cast<int>(rgb.height);
    const bool bgr = (rgb.encoding == "bgr8");
    if (!bgr && rgb.encoding != "rgb8") {
      return out;
    }

    const int gw = w / kCell;
    const int gh = h / kCell;
    std::vector<uint8_t> grid(static_cast<size_t>(gw) * gh, CLS_NONE);

    // 1) 4x4 网格上按 4 个采样点多数投票得到每格颜色类别
    const uint8_t * data = rgb.data.data();
    for (int gy = 0; gy < gh; ++gy) {
      for (int gx = 0; gx < gw; ++gx) {
        int cnt[6] = {0, 0, 0, 0, 0, 0};
        for (int dy = 0; dy < kCell; dy += kSample) {
          const int py = gy * kCell + dy;
          const uint8_t * row = data + static_cast<size_t>(py) * rgb.step;
          for (int dx = 0; dx < kCell; dx += kSample) {
            const int px = gx * kCell + dx;
            const uint8_t * p = row + static_cast<size_t>(px) * 3;
            const uint8_t r = bgr ? p[2] : p[0];
            const uint8_t g = p[1];
            const uint8_t b = bgr ? p[0] : p[2];
            cnt[classifyRgb(r, g, b)]++;
          }
        }
        int best_cls = CLS_NONE;
        int best_cnt = 0;
        for (int c = 1; c < 6; ++c) {
          if (cnt[c] > best_cnt) {
            best_cnt = cnt[c];
            best_cls = c;
          }
        }
        if (best_cnt >= 2) {
          grid[static_cast<size_t>(gy) * gw + gx] = static_cast<uint8_t>(best_cls);
        }
      }
    }

    // 2) 每类做 8 邻域连通域
    std::vector<uint8_t> visited(static_cast<size_t>(gw) * gh, 0);
    std::vector<Blob> blobs;
    std::vector<int> stack;
    for (int gy = 0; gy < gh; ++gy) {
      for (int gx = 0; gx < gw; ++gx) {
        const size_t idx = static_cast<size_t>(gy) * gw + gx;
        if (visited[idx] || grid[idx] == CLS_NONE) {
          continue;
        }
        const uint8_t cls = grid[idx];
        Blob b;
        b.cls = cls;
        b.x0 = gx;
        b.x1 = gx;
        b.y0 = gy;
        b.y1 = gy;
        stack.clear();
        stack.push_back(static_cast<int>(idx));
        visited[idx] = 1;
        while (!stack.empty()) {
          const int cur = stack.back();
          stack.pop_back();
          const int cy = cur / gw;
          const int cx = cur % gw;
          b.cells++;
          b.x0 = std::min(b.x0, cx);
          b.x1 = std::max(b.x1, cx);
          b.y0 = std::min(b.y0, cy);
          b.y1 = std::max(b.y1, cy);
          for (int ny = cy - 1; ny <= cy + 1; ++ny) {
            for (int nx = cx - 1; nx <= cx + 1; ++nx) {
              if (nx < 0 || ny < 0 || nx >= gw || ny >= gh) {
                continue;
              }
              const size_t nidx = static_cast<size_t>(ny) * gw + nx;
              if (!visited[nidx] && grid[nidx] == cls) {
                visited[nidx] = 1;
                stack.push_back(static_cast<int>(nidx));
              }
            }
          }
        }
        blobs.push_back(b);
      }
    }

    // 3) 同类相邻块合并（白色边框/文字会把公告栏切成多块）
    bool merged = true;
    while (merged) {
      merged = false;
      for (size_t i = 0; i < blobs.size() && !merged; ++i) {
        for (size_t j = i + 1; j < blobs.size(); ++j) {
          if (blobs[i].cls != blobs[j].cls) {
            continue;
          }
          const int gap = 2;
          const bool overlap =
            blobs[i].x0 - gap <= blobs[j].x1 && blobs[j].x0 - gap <= blobs[i].x1 &&
            blobs[i].y0 - gap <= blobs[j].y1 && blobs[j].y0 - gap <= blobs[i].y1;
          if (!overlap) {
            continue;
          }
          blobs[i].x0 = std::min(blobs[i].x0, blobs[j].x0);
          blobs[i].y0 = std::min(blobs[i].y0, blobs[j].y0);
          blobs[i].x1 = std::max(blobs[i].x1, blobs[j].x1);
          blobs[i].y1 = std::max(blobs[i].y1, blobs[j].y1);
          blobs[i].cells += blobs[j].cells;
          blobs.erase(blobs.begin() + static_cast<long>(j));
          merged = true;
          break;
        }
      }
    }

    // 4) 尺寸/填充率过滤 + 深度反算物理尺寸判型（1=公告栏，2=指示标识/窗户）
    for (const auto & b : blobs) {
      const int bw = (b.x1 - b.x0 + 1) * kCell;
      const int bh = (b.y1 - b.y0 + 1) * kCell;
      if (bw < 32 || bh < 24) {
        continue;
      }
      const double fill = static_cast<double>(b.cells) /
        static_cast<double>((b.x1 - b.x0 + 1) * (b.y1 - b.y0 + 1));
      if (fill < 0.30) {
        continue;
      }

      Candidate c;
      c.cls = b.cls;
      c.x0 = b.x0 * kCell;
      c.y0 = b.y0 * kCell;
      c.x1 = std::min(b.x1 * kCell + (kCell - 1), w - 1);
      c.y1 = std::min(b.y1 * kCell + (kCell - 1), h - 1);
      c.fill = fill;
      c.depth_m = medianDepth(depth, c.x0, c.y0, c.x1, c.y1);

      if (c.depth_m > 0.0 && fx_ > 1.0 && fy_ > 1.0) {
        c.width_m = static_cast<double>(c.x1 - c.x0 + 1) * c.depth_m / fx_;
        c.height_m = static_cast<double>(c.y1 - c.y0 + 1) * c.depth_m / fy_;
      }

      const bool size_ok = c.depth_m > 0.0 && c.width_m >= 0.85 && c.width_m <= 1.75 &&
        c.height_m >= 0.60 && c.height_m <= 1.35;
      const double aspect = (c.height_m > 1e-6) ? c.width_m / c.height_m : 0.0;
      const bool aspect_ok = size_ok && aspect >= 1.0 && aspect <= 1.9;

      if (c.cls == CLS_LIGHTBLUE) {
        c.type = 2;  // 窗户一律不计入公告栏（AC-4）
      } else {
        c.type = (size_ok && aspect_ok) ? 1 : 2;
      }

      if (c.type == 1) {
        c.confidence = std::min(1.0, 0.45 + 0.55 * fill);
      } else {
        if (!(c.depth_m > 0.0 && c.width_m >= 0.20 && c.width_m <= 3.0)) {
          continue;  // 太小的色块（远距离文字/噪点）不发布
        }
        c.confidence = 0.5;
      }
      out.push_back(c);
    }

    // 公告栏优先，其次按面积降序
    std::sort(
      out.begin(), out.end(), [](const Candidate & a, const Candidate & b) {
        if (a.type != b.type) {
          return a.type < b.type;
        }
        return (a.x1 - a.x0) * (a.y1 - a.y0) > (b.x1 - b.x0) * (b.y1 - b.y0);
      });
    if (out.size() > static_cast<size_t>(kMaxDetections)) {
      out.resize(static_cast<size_t>(kMaxDetections));
    }

    static bool logged_once = false;
    if (!out.empty() && !logged_once) {
      logged_once = true;
      for (const auto & c : out) {
        RCLCPP_INFO(
          get_logger(),
          "[det] cls=%s type=%u bbox=[%d,%d,%d,%d] depth=%.3f size=%.3fx%.3f fill=%.2f",
          clsName(c.cls), static_cast<unsigned>(c.type), c.x0, c.y0, c.x1, c.y1,
          c.depth_m, c.width_m, c.height_m, c.fill);
      }
    }
    return out;
  }

  // ---------- 成员 ----------

  double max_dt_ms_ = 50.0;
  double fx_ = 0.0;
  double fy_ = 0.0;
  double cx_ = 0.0;
  double cy_ = 0.0;
  bool have_info_ = false;
  double scan_range_ = -1.0;

  std::deque<StampedImage> rgb_buf_;
  std::deque<StampedImage> depth_buf_;

  uint64_t frame_seq_ = 0;
  uint64_t aligned_count_ = 0;
  uint64_t dropped_count_ = 0;
  uint64_t frames_with_det_ = 0;
  uint64_t det_msgs_total_ = 0;
  double max_gap_s_ = 0.0;
  std::vector<double> dt_all_;

  rclcpp::Time last_pub_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_summary_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_debug_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<corridor_interfaces::msg::NoticeDetection>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_color_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace corridor_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<corridor_perception::NoticeDetectionNode>());
  rclcpp::shutdown();
  return 0;
}

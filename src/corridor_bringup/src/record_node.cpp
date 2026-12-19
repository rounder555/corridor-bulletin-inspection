// record_node: T-0005 结构化日志（可复现、可追溯）
//
// 按 docs/INTERFACES.md §5 冻结字段逐列写 CSV，一行一条：
//   timestamp, record_type, frame_id, robot_x, robot_y, yaw,
//   linear_vel, angular_vel,
//   notice_id, notice_text, confidence, notice_status,
//   notice_x, notice_y, notice_z,
//   aligned_rgb_depth_dt_ms
//
// 约定：
//   * `state` 行按 logging.rate_hz（默认 10 Hz，仿真时钟）周期写；
//     识别类字段（notice_*）无结果时留空，不填 0 冒充。
//   * `recognition` 行来自 /recognition/notice_results；T-0003 已取消（D-044），
//     该话题无发布者，故当前不会产生 recognition 行；字段列保留以备后续。
//   * 文件命名 run_YYYYmmdd_HHMMSS.csv，落盘由 record.dir 指定（launch 传 <ws>/logs）。
//   * 计时一律用仿真时钟；拿不到 /clock 之前不写行，避免时间戳为 0。

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>

namespace
{
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class RecordNode : public rclcpp::Node
{
public:
  RecordNode()
  : rclcpp::Node("record_node")
  {
    dir_ = declare_parameter<std::string>("record.dir", "logs");
    const double rate = declare_parameter<double>("logging.rate_hz", 10.0);

    std::error_code ec;
    std::filesystem::create_directories(dir_, ec);
    if (ec) {
      RCLCPP_ERROR(get_logger(), "无法创建记录目录 %s：%s", dir_.c_str(), ec.message().c_str());
      return;
    }
    const std::string path = dir_ + "/" + make_filename();
    file_.open(path, std::ios::out | std::ios::trunc);
    if (!file_.is_open()) {
      RCLCPP_ERROR(get_logger(), "无法打开记录文件 %s", path.c_str());
      return;
    }
    file_ << "timestamp,record_type,frame_id,robot_x,robot_y,yaw,"
             "linear_vel,angular_vel,"
             "notice_id,notice_text,confidence,notice_status,"
             "notice_x,notice_y,notice_z,"
             "aligned_rgb_depth_dt_ms\n";
    file_ << std::fixed;
    RCLCPP_INFO(get_logger(), "结构化日志 → %s（%.0f Hz）", path.c_str(), rate);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(20),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;
        yaw_ = yaw_of(msg->pose.pose.orientation);
        v_ = msg->twist.twist.linear.x;
        w_ = msg->twist.twist.angular.z;
        have_odom_ = true;
      });

    // 用节点时钟（use_sim_time 下即仿真时钟）建定时器：/clock 未就绪前不产生 state 行
    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate));
    timer_ = rclcpp::create_timer(
      this, get_clock(), period, [this]() {write_state();});
  }

  ~RecordNode() override
  {
    if (file_.is_open()) {
      file_.flush();
    }
  }

private:
  static std::string make_filename()
  {
    const auto now = std::chrono::system_clock::now();
    const std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
    localtime_r(&t, &tm);
    char buf[32];
    std::strftime(buf, sizeof(buf), "run_%Y%m%d_%H%M%S.csv", &tm);
    return buf;
  }

  void write_state()
  {
    if (!file_.is_open() || !have_odom_) {
      return;
    }
    const double ts = now().seconds();
    if (ts <= 0.0) {          // 仿真时钟未就绪
      return;
    }
    file_ << std::setprecision(3) << ts << ",state,map,"
          << x_ << "," << y_ << "," << yaw_ << ","
          << v_ << "," << w_
          << ",,,,,,,,"      // notice_id/text/confidence/status/x/y/z + rgb_depth_dt 留空
          << "\n";
    if (++rows_ % 50 == 0) {
      file_.flush();
    }
  }

  std::string dir_;
  std::ofstream file_;
  size_t rows_{0};
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  double v_{0.0};
  double w_{0.0};
  bool have_odom_{false};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RecordNode>());
  rclcpp::shutdown();
  return 0;
}

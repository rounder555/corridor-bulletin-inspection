// odom_path_publisher: 订阅 /odom, 累计位姿并发布 /trajectory (nav_msgs/Path)
// 供 RViz2 显示运动轨迹 (T-0001 AC-9, 4.6)。使用仿真时钟。
//
// T-0005 轨迹显示收口：原先每帧 /odom（约 100 Hz）都追加一个点并只保留 4000 点，
// 一轮巡检约 170 s 时轨迹只剩最近 40 s，"整轮轨迹"看不全。现改为按仿真时间抽稀
// 到 10 Hz、上限 20000 点（2000 s），一轮/多轮巡检都能完整显示；RViz Path 与
// 结构化日志（record_node 的 10 Hz state 行）同频同源，便于按时间戳逐点比对。
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/empty.hpp>

namespace
{
constexpr double kMinDtS = 0.10;      // 10 Hz 抽稀
constexpr size_t kMaxPoses = 20000;   // 2000 s 覆盖
}  // namespace

class OdomPathPublisher : public rclcpp::Node
{
public:
  OdomPathPublisher() : Node("odom_path_publisher")
  {
    path_.header.frame_id = "map";
    sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 20,
        std::bind(&OdomPathPublisher::odom_callback, this, std::placeholders::_1));
    pub_ = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);
    // D-055：网页「重置」时清空已画出的轨迹（否则回起点后旧轨迹还挂在 RViz/看板上）
    reset_sub_ = this->create_subscription<std_msgs::msg::Empty>(
        "/inspection/reset", 10, [this](const std_msgs::msg::Empty::SharedPtr) {
          path_.poses.clear();
          last_stamp_ = 0.0;
          path_.header.stamp = this->now();
          pub_->publish(path_);
          RCLCPP_INFO(this->get_logger(), "收到 RESET，轨迹已清空");
        });
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    if (stamp <= 0.0) {
      return;
    }
    if (last_stamp_ > 0.0 && stamp - last_stamp_ < kMinDtS) {
      return;
    }
    last_stamp_ = stamp;

    geometry_msgs::msg::PoseStamped ps;
    ps.header = msg->header;
    ps.pose = msg->pose.pose;
    path_.poses.push_back(ps);
    // 限制轨迹长度, 避免无限增长
    if (path_.poses.size() > kMaxPoses) {
      path_.poses.erase(path_.poses.begin());
    }
    path_.header.stamp = msg->header.stamp;
    pub_->publish(path_);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_;
  nav_msgs::msg::Path path_;
  double last_stamp_{0.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomPathPublisher>());
  rclcpp::shutdown();
  return 0;
}

// corridor_navigation/src/nav_bridge_node.cpp
//
// 点位导航桥（T-0008 / D-038 / D-056）—— C++ 版，与 nav_bridge_node.py 行为一致。
//
// 职责：
//   1) 订阅 /goal_pose（map 系），把看板点设的路径点排成队列；
//   2) 按队列顺序直接闭环驱动：航向控制 + 激光前向扇区避障（20 Hz），
//      输出 /patrol/cmd_vel（仍由 inspection_control 限幅并独占 /cmd_vel）；
//   3) 只在 /inspection/enabled=true（控制面 RUNNING）时动，PAUSE/STOP/急停立即停；
//   4) 发布 /nav/status（JSON）、/nav/goals（剩余目标点）、/plan（剩余航段）供看板显示；
//   5) 提供 /nav/clear_goals 清空队列；/inspection/reset 时清队列 + 回起点（D-055）。
//
// 为什么不走 Nav2 控制器（D-056）：本仿真 RPP 实测只会直走/原地自转，改为直接闭环驱动。

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "gazebo_msgs/srv/set_entity_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/empty.hpp"

namespace corridor_navigation
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

double wrapAngle(double a)
{
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
  return a;
}

}  // namespace

class NavBridge : public rclcpp::Node
{
public:
  NavBridge()
  : Node("nav_bridge")
  {
    max_goals_ = declare_parameter<int>("max_goals", 20);
    home_x_ = declare_parameter<double>("home.x", -8.0);
    home_y_ = declare_parameter<double>("home.y", 0.0);
    model_name_ = declare_parameter<std::string>("home.model", "corridor_robot");
    speed_ = declare_parameter<double>("nav.speed_mps", 0.22);
    max_w_ = declare_parameter<double>("nav.max_w_rps", 0.80);
    kp_ = declare_parameter<double>("nav.heading_gain", 1.60);
    goal_tol_ = declare_parameter<double>("nav.goal_tol_m", 0.18);
    stop_dist_ = declare_parameter<double>("nav.front_stop_m", 0.34);
    slow_dist_ = declare_parameter<double>("nav.front_slow_m", 0.80);

    const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(5);

    sub_enabled_ = create_subscription<std_msgs::msg::Bool>(
      "/inspection/enabled", latched,
      std::bind(&NavBridge::onEnabled, this, std::placeholders::_1));
    sub_goal_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", rclcpp::QoS(10),
      std::bind(&NavBridge::onGoal, this, std::placeholders::_1));
    sub_reset_ = create_subscription<std_msgs::msg::Empty>(
      "/inspection/reset", rclcpp::QoS(10),
      std::bind(&NavBridge::onReset, this, std::placeholders::_1));
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(20),
      std::bind(&NavBridge::onOdom, this, std::placeholders::_1));
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", sensor_qos,
      std::bind(&NavBridge::onScan, this, std::placeholders::_1));

    srv_clear_ = create_service<std_srvs::srv::Empty>(
      "/nav/clear_goals",
      std::bind(&NavBridge::onClear, this, std::placeholders::_1, std::placeholders::_2));

    set_entity_cli_ = create_client<gazebo_msgs::srv::SetEntityState>("/gazebo/set_entity_state");

    status_pub_ = create_publisher<std_msgs::msg::String>("/nav/status", rclcpp::QoS(10));
    goals_pub_ = create_publisher<nav_msgs::msg::Path>("/nav/goals", rclcpp::QoS(10));
    plan_pub_ = create_publisher<nav_msgs::msg::Path>("/plan", rclcpp::QoS(10));
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/patrol/cmd_vel", rclcpp::QoS(10));

    drive_timer_ = create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&NavBridge::onDriveTimer, this));
    status_timer_ = create_wall_timer(
      std::chrono::milliseconds(500), std::bind(&NavBridge::publishStatus, this));

    RCLCPP_INFO(
      get_logger(), "nav_bridge 就绪：/goal_pose → 闭环航向控制 + 激光前向避障（%.2f m/s）", speed_);
  }

private:
  // ---------------- 回调 ----------------

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const auto & q = msg->pose.pose.orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    pose_ = std::array<double, 3>{msg->pose.pose.position.x, msg->pose.pose.position.y, yaw};
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    scan_ = msg;
  }

  void onEnabled(const std_msgs::msg::Bool::SharedPtr msg)
  {
    if (msg->data == enabled_) {
      return;
    }
    enabled_ = msg->data;
    if (enabled_) {
      state_ = "idle";
      RCLCPP_INFO(get_logger(), "控制面已允许运行：开始推进目标队列");
    } else {
      state_ = "paused";
      RCLCPP_INFO(get_logger(), "控制面停止/暂停：停车（队列保留）");
      publishZero();
    }
    publishStatus();
  }

  void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = now();
    pose.pose = msg->pose;
    const auto & o = pose.pose.orientation;
    if (o.x == 0.0 && o.y == 0.0 && o.z == 0.0 && o.w == 0.0) {
      pose.pose.orientation.w = 1.0;
    }

    if (static_cast<int>(goals_.size()) >= max_goals_) {
      RCLCPP_WARN(
        get_logger(), "目标队列已满（%d），丢弃新点 (%.2f, %.2f)",
        max_goals_, pose.pose.position.x, pose.pose.position.y);
      return;
    }

    goals_.push_back(pose);
    RCLCPP_INFO(
      get_logger(), "收到目标点 (%.2f, %.2f)，队列 %zu 个",
      pose.pose.position.x, pose.pose.position.y, goals_.size());
    publishGoals();
    publishPlan();
    publishStatus();
  }

  void onClear(
    const std::shared_ptr<std_srvs::srv::Empty::Request>,
    std::shared_ptr<std_srvs::srv::Empty::Response> response)
  {
    resetQueue();
    RCLCPP_INFO(get_logger(), "目标队列已清空");
    (void)response;
  }

  void onReset(const std_msgs::msg::Empty::SharedPtr)
  {
    resetQueue();
    RCLCPP_INFO(
      get_logger(), "收到 RESET：目标队列清空，小车回起点 (%.1f, %.1f)", home_x_, home_y_);
    teleportHome();
  }

  void resetQueue()
  {
    goals_.clear();
    current_.reset();
    state_ = "idle";
    remaining_m_ = -1.0;
    index_ = 0;
    done_count_ = 0;
    fail_count_ = 0;
    publishZero();
    publishGoals();
    publishPlan();
    publishStatus();
  }

  void teleportHome()
  {
    if (!set_entity_cli_->service_is_ready()) {
      RCLCPP_WARN(
        get_logger(),
        "Gazebo 回位服务 /gazebo/set_entity_state 不可用（非仿真或未就绪），"
        "本次 RESET 只清队列、不移动车体");
      return;
    }
    auto req = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
    req->state.name = model_name_;
    req->state.pose.position.x = home_x_;
    req->state.pose.position.y = home_y_;
    req->state.pose.position.z = 0.05;  // 与 spawn_entity 的 -z 0.05 一致
    req->state.pose.orientation.x = 0.0;
    req->state.pose.orientation.y = 0.0;
    req->state.pose.orientation.z = 0.0;
    req->state.pose.orientation.w = 1.0;  // 朝向 +x，与出生姿态一致
    req->state.twist = geometry_msgs::msg::Twist();
    req->state.reference_frame = "world";
    set_entity_cli_->async_send_request(
      req, [this](rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedFuture future) {
        try {
          future.get();
          RCLCPP_INFO(get_logger(), "小车已回到起点 (%.1f, %.1f)", home_x_, home_y_);
        } catch (const std::exception & exc) {
          RCLCPP_ERROR(get_logger(), "回起点失败：%s", exc.what());
        }
      });
  }

  // ---------------- 闭环驱动 ----------------

  double sectorMin(double lo, double hi) const
  {
    if (!scan_) {
      return 99.0;
    }
    const auto & msg = *scan_;
    if (msg.angle_increment == 0.0f) {
      return 99.0;
    }
    const int n = static_cast<int>(msg.ranges.size());
    const int i0 = std::max(0, static_cast<int>((lo - msg.angle_min) / msg.angle_increment));
    const int i1 = std::min(n - 1, static_cast<int>((hi - msg.angle_min) / msg.angle_increment));
    double best = 99.0;
    for (int i = i0; i <= i1; ++i) {
      const double r = msg.ranges[static_cast<size_t>(i)];
      if (0.02 < r && r < best) {
        best = r;
      }
    }
    return best;
  }

  void onDriveTimer()
  {
    if (!enabled_ || !pose_) {
      return;
    }
    if (!current_) {
      if (goals_.empty()) {
        if (state_ != "idle") {
          state_ = "idle";
          publishZero();
        }
        return;
      }
      current_ = goals_.front();
      goals_.pop_front();
      index_++;
      state_ = "navigating";
      RCLCPP_INFO(
        get_logger(), "导航目标 #%d → (%.2f, %.2f)", index_,
        current_->pose.position.x, current_->pose.position.y);
      publishGoals();
      publishPlan();
      publishStatus();
    }

    const double x = (*pose_)[0];
    const double y = (*pose_)[1];
    const double yaw = (*pose_)[2];
    const double gx = current_->pose.position.x;
    const double gy = current_->pose.position.y;
    const double dist = std::hypot(gx - x, gy - y);
    remaining_m_ = dist;
    if (dist <= goal_tol_) {
      RCLCPP_INFO(
        get_logger(), "到达目标 (%.2f, %.2f)，剩余 %zu 个", gx, gy, goals_.size());
      done_count_++;
      current_.reset();
      state_ = "succeeded";
      publishZero();  // 到点即停，别让最后一条速度留在 /patrol/cmd_vel
      publishGoals();
      publishPlan();
      publishStatus();
      return;
    }

    double err = wrapAngle(std::atan2(gy - y, gx - x) - yaw);
    const double front = sectorMin(-0.55, 0.55);   // ±31.5°
    const double left = sectorMin(0.30, 1.20);     // 17° ~ 69°
    const double right = sectorMin(-1.20, -0.30);  // -69° ~ -17°

    double v = speed_;
    if (front < slow_dist_) {
      const double span = std::max(0.01, slow_dist_ - stop_dist_);
      const double ratio = std::min(1.0, std::max(0.0, (slow_dist_ - front) / span));
      const double side = (left >= right) ? 1.0 : -1.0;  // 往更空的一侧让
      err = wrapAngle(err + side * 0.85 * ratio);
      v = std::max(0.05, speed_ * (1.0 - ratio));
    }
    if (front < stop_dist_) {
      v = 0.0;
      const double side = (left >= right) ? 1.0 : -1.0;
      err = side * 0.9;  // 原地转向空侧找路
    }
    if (std::fabs(err) > 1.10) {
      v = 0.0;
    }

    double w = std::max(-max_w_, std::min(max_w_, kp_ * err));
    if (std::fabs(err) < 0.02) {
      w = 0.0;
    }
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = v;
    cmd.angular.z = w;
    cmd_pub_->publish(cmd);

    tick_++;
    if (tick_ % 20 == 0) {  // 1 Hz
      publishStatus();
    }
  }

  void publishZero()
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
  }

  // ---------------- 发布 ----------------

  void publishStatus()
  {
    const int total = static_cast<int>(goals_.size()) + (current_ ? 1 : 0);
    char buf[512];
    std::snprintf(
      buf, sizeof(buf),
      "{\"state\": \"%s\", \"enabled\": %s, \"index\": %d, \"total\": %d, "
      "\"remaining_m\": %.3f, \"done\": %d, \"failed\": %d}",
      state_.c_str(), enabled_ ? "true" : "false", index_, total,
      remaining_m_, done_count_, fail_count_);
    std_msgs::msg::String msg;
    msg.data = buf;
    status_pub_->publish(msg);
  }

  void publishGoals()
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = now();
    if (current_) {
      path.poses.push_back(*current_);
    }
    for (const auto & g : goals_) {
      path.poses.push_back(g);
    }
    goals_pub_->publish(path);
  }

  void publishPlan()
  {
    if (!pose_) {
      return;
    }
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = now();

    std::vector<std::pair<double, double>> pts;
    pts.emplace_back((*pose_)[0], (*pose_)[1]);
    if (current_) {
      pts.emplace_back(current_->pose.position.x, current_->pose.position.y);
    }
    for (const auto & g : goals_) {
      pts.emplace_back(g.pose.position.x, g.pose.position.y);
    }

    bool have_prev = false;
    double px = 0.0;
    double py = 0.0;
    for (const auto & pt : pts) {
      const double cx = pt.first;
      const double cy = pt.second;
      if (!have_prev) {
        geometry_msgs::msg::PoseStamped p;
        p.header = path.header;
        p.pose.position.x = cx;
        p.pose.position.y = cy;
        p.pose.orientation.w = 1.0;
        path.poses.push_back(p);
        px = cx;
        py = cy;
        have_prev = true;
        continue;
      }
      const double dx = cx - px;
      const double dy = cy - py;
      const int n = std::max(1, static_cast<int>(std::hypot(dx, dy) / 0.02));
      for (int k = 1; k <= n; ++k) {
        geometry_msgs::msg::PoseStamped p;
        p.header = path.header;
        p.pose.position.x = px + dx * static_cast<double>(k) / static_cast<double>(n);
        p.pose.position.y = py + dy * static_cast<double>(k) / static_cast<double>(n);
        p.pose.orientation.w = 1.0;
        path.poses.push_back(p);
      }
      px = cx;
      py = cy;
    }
    plan_pub_->publish(path);
  }

  // ---------------- 成员 ----------------

  int max_goals_ = 20;
  double home_x_ = -8.0;
  double home_y_ = 0.0;
  std::string model_name_ = "corridor_robot";
  double speed_ = 0.22;
  double max_w_ = 0.80;
  double kp_ = 1.60;
  double goal_tol_ = 0.18;
  double stop_dist_ = 0.34;
  double slow_dist_ = 0.80;

  std::deque<geometry_msgs::msg::PoseStamped> goals_;
  std::optional<geometry_msgs::msg::PoseStamped> current_;
  bool enabled_ = false;
  std::string state_ = "idle";
  double remaining_m_ = -1.0;
  int index_ = 0;
  int done_count_ = 0;
  int fail_count_ = 0;
  std::optional<std::array<double, 3>> pose_;  // (x, y, yaw)
  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  int tick_ = 0;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enabled_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_reset_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr srv_clear_;
  rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedPtr set_entity_cli_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr goals_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;

  rclcpp::TimerBase::SharedPtr drive_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace corridor_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<corridor_navigation::NavBridge>());
  rclcpp::shutdown();
  return 0;
}

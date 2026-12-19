// 巡检路径跟随节点（T-0004：纯激光反应式避让）
//
// 职责边界：
//   * 只在 /inspection/enabled == true 时运动；速度经 /patrol/cmd_vel 交给控制面，
//     由控制面限幅后独占发布 /cmd_vel（T-0007 冻结约束，见 D-035）。
//   * 只用 /odom 做「原地转向 + 直行到位」的简单导航，不做定位/建图（SLAM/Nav2 见 T-0008）。
//   * 避让只用 /scan（+ /odom 位姿换算），不订阅任何 /camera/*；不查表找预置让位点，
//     横向让位目标由实时激光点云「选道」算出（D-040）。
//
// 避让算法（纯激光反应式，20 Hz）：
//   1) 激光点世界化：/scan 每点按 /odom 位姿换算到世界系，滤掉墙面/公告栏/窗（|y|>1.35），
//      得到「障碍物表面点」（车体半径换算后的表面距 = 读数 - 0.13）。
//   2) 选道：把走廊横向切成 0.15 m 一条的车道（y=-0.90…+0.90），对每条车道在
//      「车头前方 -0.3 m ~ 预瞄距离」窗口内求最近障碍表面到车道中线的距离，
//      减去车体半径得到该车道的通行余量；只在余量 ≥ safety_m+0.08 的车道里挑
//      离航点横位最近的一条（余量越大越优先）；全被挡时选余量最大的车道并降速。
//   3) 控制：把目标点设为 (前方 0.6 m, 目标车道)，航向误差大先原地转，否则边走边纠偏；
//      车道切换限速平滑（≤0.8 m/s 横移），避免左右抽搐。
//   4) 减速/停车：前向扇区（±front_sector_deg/2）最小表面距 < slow_radius 按比例降速，
//      并按「制动提前量」反解允许速度 v ≤ (表面距 - safety_m) / brake_lead_s，
//      使车速在到达 safety_m 前自然收敛到 0（补偿 50 ms 定时 + 83 ms 雷达 + 50 ms 控制面
//      的约 0.18 s 链路延迟）；< safety_m 零速；连续停车 >2.5 s 且后方空时倒车 1.2 s 脱困。
//   5) 阻塞判定（AC-11）：把前向窗口内障碍横向区间与两侧墙面合并，求最大连通空隙；
//      空隙 < blocked_width_m（车宽 0.28 + 两侧各 0.30 = 0.88 m）即物理不可通行 →
//      锁存 blocked：零速、禁止倒车蹭行、日志 WARN 一次，空隙恢复 ≥阈值+0.05 才解除。
//
// 路线（世界坐标 x/y/yaw，起点 (-8.0, 0.0)；/odom 与 world 同源，坐标可直接比较）：
//   (-6,-0.51,+90°) → (-2,+0.51,-90°) → (+2,-0.51,+90°) → (+6,+0.51,-90°) → 回起点
// 4 个目标点分别正对 4 块公告栏（板面 y=±1.49，机位距板面 2.0 m），到点后停 dwell_s 秒。

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <corridor_interfaces/msg/inspection_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

namespace
{
constexpr uint8_t kStateIdle = 0;
constexpr uint8_t kStatePaused = 2;
constexpr double kInf = std::numeric_limits<double>::infinity();
// 走廊可用横向半宽（墙面 y=±1.5 减去公告栏/窗凸出后的保守值，与选道限位同源）
constexpr double kWallHalfY = 1.32;

double norm_angle(double a)
{
  while (a > M_PI) {
    a -= 2.0 * M_PI;
  }
  while (a < -M_PI) {
    a += 2.0 * M_PI;
  }
  return a;
}

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

struct Waypoint
{
  double x;
  double y;
  double yaw;
  const char * name;
  bool align{true};   // true=公告栏停靠点（到点转身对准板面）；false=回起点
};

// 一段障碍（激光按角度/距离跳变分段后的横向/纵向区间，世界系）
// y_lo/y_hi 已按"可见宽度的一半 + 0.10 m"补厚，避免绕到障碍远侧时漏算本体厚度
struct ObstacleSeg
{
  double x_lo;
  double x_hi;
  double y_lo;
  double y_hi;
  double raw_lo;    // 未补厚的可见横向区间（AC-11 可通行宽度用）
  double raw_hi;
  double surface;   // 段内最近表面距
};
}  // namespace

class PatrolNode : public rclcpp::Node
{
public:
  PatrolNode()
  : rclcpp::Node("corridor_patrol")
  {
    speed_mps_ = declare_parameter<double>("patrol.speed_mps", 0.30);
    dwell_s_ = declare_parameter<double>("patrol.dwell_s", 3.0);
    goal_tol_m_ = declare_parameter<double>("patrol.goal_tol_m", 0.15);
    max_angular_rps_ = declare_parameter<double>("patrol.max_angular_rps", 0.60);
    turn_gain_ = declare_parameter<double>("patrol.turn_gain", 1.60);
    loop_ = declare_parameter<bool>("patrol.loop", true);
    loop_pause_s_ = declare_parameter<double>("patrol.loop_pause_s", 5.0);

    // ---- 纯激光反应式避让（T-0004，键名见 docs/INTERFACES.md §4）----
    safety_m_ = declare_parameter<double>("avoidance.safety_m", 0.30);
    front_sector_deg_ = declare_parameter<double>("avoidance.front_sector_deg", 120.0);
    slow_radius_m_ = declare_parameter<double>("avoidance.slow_radius_m", 1.60);
    max_linear_mps_ = declare_parameter<double>("avoidance.max_linear_mps", 0.50);
    max_avoid_angular_rps_ = declare_parameter<double>("avoidance.max_angular_rps", 0.80);
    robot_radius_m_ = declare_parameter<double>("avoidance.robot_radius_m", 0.13);
    lane_limit_m_ = declare_parameter<double>("avoidance.lane_limit_m", 1.05);
    lane_margin_m_ = declare_parameter<double>("avoidance.lane_margin_m", 0.10);
    lookahead_m_ = declare_parameter<double>("avoidance.lookahead_m", 2.00);
    ttc_s_ = declare_parameter<double>("avoidance.ttc_s", 4.0);
    brake_lead_s_ = declare_parameter<double>("avoidance.brake_lead_s", 0.40);
    blocked_width_m_ = declare_parameter<double>("avoidance.blocked_width_m", 0.88);
    // 车头净空走廊半宽：横向偏置在这个范围内才算「挡在前进路径上」（制动/急停判据）
    path_half_m_ = declare_parameter<double>("avoidance.path_half_m", 0.30);
    // 倒车腾空间（"先退再横移"）：默认关闭。R8/R9 实测在本走廊里会把 AC-1 从
    // 199 s 拖到 320 s、表面距掉到 0.279 m（退完再进时横移反而更贴近障碍），
    // 只在 AC-2 那种 S 形夹道里可能有用，留参数便于后续单独验证。
    backoff_enable_ = declare_parameter<bool>("avoidance.backoff_enable", false);

    // 4 块公告栏停靠点 + 回起点（世界坐标，/odom 与 world 同源）
    // D-040：删除 pass_ball_* 预置让位点，篮球/垃圾桶/箱子/行人一律走实时激光选道
    waypoints_ = {
      {-6.0, -0.51, M_PI / 2.0, "bulletin_01", true},
      {-2.0, 0.51, -M_PI / 2.0, "bulletin_03", true},
      {2.0, -0.51, M_PI / 2.0, "bulletin_02", true},
      {6.0, 0.51, -M_PI / 2.0, "bulletin_04", true},
      {-8.0, 0.0, 0.0, "start", false},
    };

    const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    enabled_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/inspection/enabled", latched,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {on_enabled(msg->data);});
    state_sub_ = create_subscription<corridor_interfaces::msg::InspectionState>(
      "/inspection/state", latched,
      [this](const corridor_interfaces::msg::InspectionState::SharedPtr msg) {last_state_ = msg->state;});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;
        yaw_ = yaw_of(msg->pose.pose.orientation);
        have_odom_ = true;
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {on_scan(*msg);});

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/patrol/cmd_vel", rclcpp::QoS(1));
    // AC-11：可通行宽度不足时上报（控制面写进 /inspection/state.detail 的 blocked）
    blocked_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/patrol/blocked",
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

    // 20 Hz：障碍出现到首次降速的延迟预算 = 50 ms 定时 + 83 ms 雷达周期 + 50 ms 控制面周期
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {on_timer();});

    // D-055：网页「重置」→ 清空任务、回到第 1 个航点（车体回起点由 nav_bridge 负责）
    reset_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/inspection/reset", rclcpp::QoS(10),
      [this](const std_msgs::msg::Empty::SharedPtr) {
        stop();
        reset_mission();
        RCLCPP_INFO(get_logger(), "收到 RESET，巡检任务已重置（下一航点 %s）", waypoints_[0].name);
      });

    RCLCPP_INFO(
      get_logger(),
      "巡检节点就绪：%zu 个目标点，速度 %.2f m/s，停靠 %.1f s；"
      "避让 safety=%.2f m slow=%.2f m 扇区=%.0f° 车道限位=%.2f m 制动提前=%.2f s 阻塞宽度=%.2f m",
      waypoints_.size(), speed_mps_, dwell_s_,
      safety_m_, slow_radius_m_, front_sector_deg_, lane_limit_m_,
      brake_lead_s_, blocked_width_m_);
  }

private:
  void on_enabled(bool value)
  {
    if (value && !enabled_) {
      if (last_state_ != kStatePaused) {
        reset_mission();
      }
      RCLCPP_INFO(get_logger(), "收到 /inspection/enabled=true，开始/继续巡检（目标 %zu）", idx_ + 1);
    } else if (!value && enabled_) {
      RCLCPP_INFO(get_logger(), "收到 /inspection/enabled=false，立即停车");
    }
    enabled_ = value;
    if (!enabled_) {
      stop();
      // AC-11（QA-R12-01）：停车/暂停时**不清空**阻塞锁存，否则控制面的
      // state.detail 会在场景收尾瞬间被覆盖成空串（时序竞态）。阻塞态只在
      // reset_mission()（新任务开始）或空隙恢复时发布 false。
      blocked_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }
  }

  void reset_mission()
  {
    idx_ = 0;
    phase_ = Phase::NAV;
    dwell_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    done_ = false;
    blocked_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    reverse_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    blocked_ = false;
    publish_blocked(false);   // 新任务开始才清空阻塞上报（AC-11 / QA-R12-01）
    blocked_enter_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    backoff_start_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    backoff_done_ = false;
    commit_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    have_release_ = false;
    last_release_side_ = 0;
    last_release_x_ = 0.0;
    last_pub_v_ = 0.0;
    last_pub_w_ = 0.0;
    path_surface_ = kInf;
    target_lane_ = 0.0;
    commit_ = false;
    stuck_x_ = x_;
    stuck_y_ = y_;
  }

  // 推进到下一个航点；到头则结束或按 loop 开下一轮
  void advance()
  {
    ++idx_;
    if (idx_ >= waypoints_.size()) {
      if (!loop_) {
        done_ = true;
        RCLCPP_INFO(get_logger(), "巡检路线完成，已停车（等待 STOP/RESET）");
        return;
      }
      idx_ = 0;
      phase_ = Phase::REST;
      rest_until_ = now() + rclcpp::Duration::from_seconds(loop_pause_s_);
      RCLCPP_INFO(
        get_logger(), "已巡检完一轮（4 块公告栏 + 回起点），%.1f s 后自动开始下一轮",
        loop_pause_s_);
      return;
    }
    phase_ = Phase::NAV;
    RCLCPP_INFO(get_logger(), "前往下一目标 %s", waypoints_[idx_].name);
  }

  // ---- 激光处理：分段成横向区间 + 前向扇区最小表面距 + 接近速度 + 后方余量 ----
  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    const double half = front_sector_deg_ * M_PI / 360.0;
    double sector_surface = kInf;
    double sector_bearing = 0.0;
    double rear_surface = kInf;
    double path_surface = kInf;   // 车头净空走廊（±path_half_m_）最近表面距
    segs_.clear();

    // 分段累积器（按扫描角顺序，角度跳变 >4° 或距离跳变 >0.4 m 视为新障碍）
    double cur_lo = kInf, cur_hi = -kInf, cur_xlo = kInf, cur_xhi = -kInf, cur_surf = kInf;
    double prev_a = 0.0, prev_r = 0.0;
    bool have_cur = false;
    auto flush = [&]() {
      if (have_cur) {
        const double hw = std::max(0.5 * (cur_hi - cur_lo), 0.12);
        segs_.push_back({cur_xlo, cur_xhi, cur_lo - hw, cur_hi + hw, cur_lo, cur_hi, cur_surf});
      }
      cur_lo = kInf; cur_hi = -kInf; cur_xlo = kInf; cur_xhi = -kInf; cur_surf = kInf;
      have_cur = false;
    };

    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double r = static_cast<double>(scan.ranges[i]);
      if (!std::isfinite(r) || r < scan.range_min || r > 8.0) {
        continue;
      }
      const double wx = x_ + std::cos(yaw_ + a) * r;
      const double wy = y_ + std::sin(yaw_ + a) * r;
      if (std::fabs(wy) > 1.35) {
        // 墙体/公告栏/窗：由车道限位（±0.90）保证间距，不参与选道。
        // 这里必须 flush：射线打到墙面意味着两个障碍之间**确实**有不含障碍的间隙，
        // 否则「篮球(y=0) → 墙面射线 → 墙边花盆(y=+1.0)」会被累积成一条 y[-0.20,+1.30]
        // 的假障碍带（r19 AC-1 在 x≈+1.4 反复换侧 8 次、停 28.6 s、整轮 306.8 s 的主因）。
        flush();
        continue;
      }
      const double surface = r - robot_radius_m_;
      const double aa = std::fabs(a);
      if (aa > 2.094) {   // |a| > 120°：后方（倒车脱困用）
        rear_surface = std::min(rear_surface, surface);
        continue;
      }
      // 车头「净空走廊」：只有与**车体朝向**（差速底盘前进即沿车体 x 轴）横向偏置
      // < path_half_m_ 的点才算挡在前**进路径**上。制动/急停判据用它，而不是宽 ±60°
      // 的扇区：车转身让行时，斜侧 0.4 m 的障碍在扇区里等于「正前方堵死」，v 被压成 0，
      // 既转不过去也挪不开（QA-R10 的 AC-1 在场景篮球 (+4,0) 旁连续停 65.6 s、
      // 整轮 320 s 超时；AC-3 起步段也是同一机理）。按车体朝向算天然安全：横向偏置
      // 已经过车体半径换算，|lat|<0.30 m 内的点才会被车体扫到。
      if (std::cos(a) > 0.0 && std::fabs(r * std::sin(a)) < path_half_m_) {
        path_surface = std::min(path_surface, surface);
      }
      if (aa <= half && surface < sector_surface) {
        sector_surface = surface;
        sector_bearing = a;
      }
      if (aa > 1.5708 || surface > slow_radius_m_ + 1.0) {
        flush();
        continue;
      }
      if (have_cur && (std::fabs(a - prev_a) > 0.07 || std::fabs(r - prev_r) > 0.40)) {
        flush();
      }
      prev_a = a;
      prev_r = r;
      cur_lo = std::min(cur_lo, wy);
      cur_hi = std::max(cur_hi, wy);
      cur_xlo = std::min(cur_xlo, wx);
      cur_xhi = std::max(cur_xhi, wx);
      cur_surf = std::min(cur_surf, surface);
      have_cur = true;
    }
    flush();

    // 接近速度：迎面移动障碍的闭合速度大于自车速度，用于提前预瞄
    if (have_scan_) {
      const double dt = (rclcpp::Time(scan.header.stamp) - last_scan_stamp_).seconds();
      if (dt > 0.02 && dt < 1.0 && std::isfinite(sector_surface) &&
        std::isfinite(prev_sector_surface_))
      {
        const double rate = (prev_sector_surface_ - sector_surface) / dt;
        closing_mps_ = 0.7 * closing_mps_ + 0.3 * std::max(0.0, rate);
      }
    }
    prev_sector_surface_ = sector_surface;
    last_scan_stamp_ = rclcpp::Time(scan.header.stamp);
    have_scan_ = true;

    sector_surface_ = sector_surface;
    sector_bearing_ = sector_bearing;
    rear_surface_ = rear_surface;
    path_surface_ = path_surface;

    // ---- AC-5：雷达一到就先把制动速度压下去，不等 50 ms 定时器 ----
    // 障碍出现 → 首次降速的延迟原本 = 雷达周期 83 ms + 定时器 ≤50 ms + 控制面 50 ms，
    // 实测 4 次打点在 0.10~0.32 s 抖动、偶发越过 0.30 s 口径。这里在扫描回调里直接
    // 按新扇区距离重算允许速度并立即发布（角速度沿用上一条），把定时器那一段省掉。
    // 两项分开（与定时器同一套口径）：硬制动只看「净空走廊」path_surface_，速度缩放
    // 仍看 ±60° 扇区（AC-5 的 ±50°/1.0 m 打点就靠缩放这一项在 0.2 s 内降速）。
    if (enabled_ && !done_ && last_pub_v_ > 0.03) {
      double v_imm = last_pub_v_;
      if (std::isfinite(path_surface_)) {
        v_imm = std::min(
          v_imm, std::max(0.0, (path_surface_ - safety_m_ - 0.05) / brake_lead_s_));
      }
      if (std::isfinite(sector_surface_)) {
        const double span = std::max(0.05, slow_radius_m_ - safety_m_);
        v_imm = std::min(
          v_imm, last_pub_v_ * std::clamp(
            (sector_surface_ - safety_m_) / span, 0.45, 1.0));
      }
      if (v_imm < last_pub_v_ - 0.02) {
        geometry_msgs::msg::Twist out;
        out.linear.x = v_imm;
        out.angular.z = last_pub_w_;
        publish_cmd(out);
      }
    }
  }

  // ---- 发布 /patrol/cmd_vel：记最后一次线/角速度（on_scan 的 AC-5 立即制动要用）----
  void publish_cmd(const geometry_msgs::msg::Twist & out)
  {
    last_pub_v_ = out.linear.x;
    last_pub_w_ = out.angular.z;
    cmd_pub_->publish(out);
  }

  // 段是否在车头前方（车身覆盖/侧后方的段不参与选道：它们已经绕不过去了，
  // 只由扇区安全距处理；否则会把「正贴着车身的杂物」当成前方堵路）
  bool is_ahead(const ObstacleSeg & s, double dir) const
  {
    return (dir > 0) ? (s.x_hi > x_ + 0.05) : (s.x_lo < x_ - 0.05);
  }

  // 车道通行余量：车头前方窗口内，障碍横向区间到该车道中线的距离（减车体半径）
  // clip_lo/clip_hi 用于把窗口再夹到某一障碍簇的 x 范围，避免远处障碍触发换侧
  double lane_clearance(
    double lane_y, double dir, double reach,
    double clip_lo = -kInf, double clip_hi = kInf) const
  {
    double clear = kInf;
    double lo = std::min(x_ + 0.05 * dir, x_ + reach * dir);
    double hi = std::max(x_ + 0.05 * dir, x_ + reach * dir);
    lo = std::max(lo, clip_lo);
    hi = std::min(hi, clip_hi);
    if (hi < lo) {
      return 2.0;
    }
    for (const auto & s : segs_) {
      if (s.x_hi < lo || s.x_lo > hi) {
        continue;
      }
      double d = 0.0;
      if (lane_y < s.y_lo) {
        d = s.y_lo - lane_y;
      } else if (lane_y > s.y_hi) {
        d = lane_y - s.y_hi;
      }
      clear = std::min(clear, d - robot_radius_m_);
    }
    return std::isfinite(clear) ? clear : 2.0;
  }

  // 前向窗口内的「最小横截面可通行宽度」——AC-11 阻塞判据。
  // 沿前进方向取若干横截面（障碍区间端点与中点处宽度最小），每个截面求最大连通空隙，
  // 取窗口内最小值。语义：只要存在一个横截面过不去（< 车宽 0.28 + 两侧各 0.30），
  // 就是物理不可通行。
  // 早期实现把整个 2 m 窗口内不同 x 的障碍区间并成一条带再求空隙，等于把
  // 「前方 2 m 里各处的障碍」当成同一处，凭空造出窄缝：AC-2 实测在走廊里
  // 误报「宽 0.61 m < 0.88 m」，反复停车累计 24 s，整轮 320 s 未跑完。
  double min_free_width(double dir, double reach) const
  {
    const double x0 = x_ + 0.10 * dir;
    const double x1 = x_ + reach * dir;
    const double lo = std::min(x0, x1);
    const double hi = std::max(x0, x1);
    if (hi <= lo) {
      return 2.0 * kWallHalfY;
    }
    std::vector<double> samples{lo, hi};
    for (const auto & s : segs_) {
      if (s.x_hi < lo || s.x_lo > hi) {
        continue;
      }
      samples.push_back(std::clamp(s.x_lo, lo, hi));
      samples.push_back(std::clamp(0.5 * (s.x_lo + s.x_hi), lo, hi));
      samples.push_back(std::clamp(s.x_hi, lo, hi));
    }
    std::sort(samples.begin(), samples.end());

    std::vector<std::pair<double, double>> iv;
    iv.reserve(segs_.size());
    double narrowest = 2.0 * kWallHalfY;
    for (double xs : samples) {
      iv.clear();
      for (const auto & s : segs_) {
        if (s.x_lo > xs || s.x_hi < xs) {
          continue;
        }
        const double a = std::max(s.y_lo, -kWallHalfY);
        const double b = std::min(s.y_hi, kWallHalfY);
        if (b > a) {
          iv.emplace_back(a, b);
        }
      }
      std::sort(iv.begin(), iv.end());
      double best = 0.0;
      double cur = -kWallHalfY;
      for (const auto & p : iv) {
        if (p.first > cur) {
          best = std::max(best, p.first - cur);
        }
        cur = std::max(cur, p.second);
        if (cur >= kWallHalfY) {
          break;
        }
      }
      best = std::max(best, kWallHalfY - cur);
      narrowest = std::min(narrowest, std::max(0.0, best));
    }
    return narrowest;
  }

  void stop()
  {
    publish_cmd(geometry_msgs::msg::Twist{});
  }

  // AC-11 阻塞状态发布（transient_local 保留最后状态），供控制面写入 state.detail
  void publish_blocked(bool value)
  {
    std_msgs::msg::Bool msg;
    msg.data = value;
    blocked_pub_->publish(msg);
    last_blocked_pub_ = now();
  }

  void on_timer()
  {
    // AC-11（QA-R12-01）：阻塞态每 1 s 重发一次（状态保持）。transient_local 只保证
    // 新订阅者拿到最后一帧，控制面一旦被别的时序覆盖，detail 就会变空串；周期重发
    // 让 detail 在整个阻塞期间稳定以 blocked 开头（含停车之后）。
    if ((now() - last_blocked_pub_).seconds() >= 1.0) {
      publish_blocked(blocked_);
    }

    geometry_msgs::msg::Twist out;
    if (!enabled_ || !have_odom_ || done_) {
      publish_cmd(out);
      return;
    }
    const auto & wp = waypoints_[idx_];

    // 到位后先转身对准公告栏，再停靠（对齐不快就超时进停靠，不卡死）
    if (phase_ == Phase::ALIGN) {
      const double yaw_err = norm_angle(wp.yaw - yaw_);
      if (std::fabs(yaw_err) < 0.10 || now() >= align_deadline_) {
        phase_ = Phase::DWELL;
        dwell_until_ = now() + rclcpp::Duration::from_seconds(dwell_s_);
        RCLCPP_INFO(get_logger(), "已对准 %s（yaw 残差 %.3f rad），停靠 %.1f s",
          wp.name, yaw_err, dwell_s_);
        publish_cmd(out);
        return;
      }
      out.angular.z = std::clamp(turn_gain_ * yaw_err, -max_angular_rps_, max_angular_rps_);
      publish_cmd(out);
      return;
    }

    if (phase_ == Phase::REST) {
      publish_cmd(out);
      if (now() >= rest_until_) {
        phase_ = Phase::NAV;
        RCLCPP_INFO(get_logger(), "开始新一轮巡检（目标 %s）", waypoints_[idx_].name);
      }
      return;
    }

    if (phase_ == Phase::DWELL) {
      publish_cmd(out);
      if (now() >= dwell_until_) {
        advance();
      }
      return;
    }

    const double dx = wp.x - x_;
    const double dy = wp.y - y_;
    const double dist = std::hypot(dx, dy);
    if (dist <= goal_tol_m_) {
      if (!wp.align) {
        RCLCPP_INFO(get_logger(), "经过 %s（x=%.2f y=%.2f，残差 %.3f m）", wp.name, x_, y_, dist);
        advance();
        publish_cmd(out);
        return;
      }
      phase_ = Phase::ALIGN;
      align_deadline_ = now() + rclcpp::Duration::from_seconds(4.0);
      RCLCPP_INFO(
        get_logger(), "到达 %s（x=%.2f y=%.2f，残差 %.3f m），开始对准板面",
        wp.name, x_, y_, dist);
      publish_cmd(out);
      return;
    }

    // ================= 纯激光反应式选道避让（T-0004） =================
    // 规则：航点车道前方窗口被障碍区间挡住 → 按「走廊哪侧更宽」选一侧并**锁定**，
    //       目标横位 = 障碍区间边缘 + 车体半径 + 安全距 + 0.03 m（由构造保证表面距 ≥0.30），
    //       越过该障碍 0.6 m 后释放；锁定期间不再左右反复挑道。
    const double psi_goal = std::atan2(dy, dx);
    const double dir = (std::cos(psi_goal) >= 0.0) ? 1.0 : -1.0;
    const double reach = std::clamp(
      std::max(lookahead_m_, closing_mps_ * ttc_s_), lookahead_m_, 3.20);
    const double need = safety_m_ + lane_margin_m_;

    // ---- AC-11 阻塞判定：前方 1.2 m 内「最小横截面可通行宽度」< 车宽 + 2×安全距
    //      → 物理不可通行（存在某个横截面没有 0.88 m 的连续空隙）----
    const double free_w = min_free_width(dir, 1.20);
    if (!blocked_ && free_w < blocked_width_m_) {
      blocked_ = true;
      blocked_enter_ = now();
      publish_blocked(true);
      RCLCPP_WARN(
        get_logger(),
        "前方最小横截面宽度 %.2f m < %.2f m（车宽 0.28 + 两侧各 %.2f m）→ 判定阻塞，停车等待",
        free_w, blocked_width_m_, safety_m_);
    } else if (blocked_ && free_w >= blocked_width_m_ + 0.05) {
      blocked_ = false;
      publish_blocked(false);
      RCLCPP_INFO(
        get_logger(), "可通行宽度恢复 %.2f m（阻塞持续 %.1f s），恢复巡检",
        free_w, (now() - blocked_enter_).seconds());
    }
    if (blocked_) {
      // 阻塞期间零速等待：不倒车、不蹭行（D-041 / AC-11），也不进入卡死恢复逻辑
      blocked_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      reverse_until_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "阻塞中：前方最小横截面宽度 %.2f m < %.2f m，保持停车（已 %.1f s）",
        free_w, blocked_width_m_, (now() - blocked_enter_).seconds());
      publish_cmd(out);
      return;
    }

    // 找挡在航点车道窗口内的最近障碍区间（只看车头前方）
    const ObstacleSeg * blocker = nullptr;
    double blocker_along = kInf;
    double y_hi_max = -kInf;   // 障碍簇的最上沿
    double y_lo_min = kInf;    // 障碍簇的最下沿
    double cluster_lo = 0.0;   // 障碍簇的 x 范围（换侧判定只在这个范围里做）
    double cluster_hi = 0.0;
    {
      const double reach_ahead = std::max(0.60, reach);
      for (const auto & s : segs_) {
        if (!is_ahead(s, dir)) {
          continue;
        }
        if (((dir > 0) ? (s.x_lo - x_) : (x_ - s.x_hi)) > reach_ahead) {
          continue;
        }
        const double d = (wp.y < s.y_lo) ? (s.y_lo - wp.y) :
          ((wp.y > s.y_hi) ? (wp.y - s.y_hi) : 0.0);
        if (d - robot_radius_m_ >= need) {
          continue;   // 该车道能过
        }
        const double along = (dir > 0) ? std::max(0.0, s.x_lo - x_) :
          std::max(0.0, x_ - s.x_hi);
        if (along < blocker_along) {
          blocker_along = along;
          blocker = &s;
        }
      }
      // 障碍簇横向包络：只合并「与被绕障碍在 x 上相邻（±0.50 m）」的段。
      // 之前把 2 m 预瞄窗口里的所有段并成一条带，会让相隔很远的两簇（如路线中心的花盆
      // 与墙边花盆）被并成横贯整条走廊的假障碍带，把两侧余量算成 0 → 选到走廊另一侧
      // 的车道后既横移不过去又不敢前进（AC-1 实测卡死 29.9 s）。
      if (blocker) {
        cluster_lo = blocker->x_lo - 0.50;
        cluster_hi = blocker->x_hi + 0.50;
        for (const auto & s : segs_) {
          if (!is_ahead(s, dir) || s.x_hi < cluster_lo || s.x_lo > cluster_hi) {
            continue;
          }
          y_hi_max = std::max(y_hi_max, s.y_hi);
          y_lo_min = std::min(y_lo_min, s.y_lo);
        }
      }
    }
    // 障碍带贴到墙上时按墙面截断，避免 room 算出负值后把一侧判成"完全不可用"
    y_hi_max = std::min(y_hi_max, kWallHalfY);
    y_lo_min = std::max(y_lo_min, -kWallHalfY);

    if (!commit_ && blocker) {
      // 走廊两侧实际可用宽度：按窗口内全部障碍簇的上/下沿算，避免绕进夹缝
      const double room_plus = 1.32 - y_hi_max;
      const double room_minus = 1.32 + y_lo_min;
      const bool plus_ok = room_plus >= 0.45;
      const bool minus_ok = room_minus >= 0.45;
      // 车已经站在障碍带的某一侧（不在带内）→ 就守在这一侧。跨到另一侧要横移 1.2~1.6 m，
      // 而障碍就在前方 0.5~2 m，横移做不完就被挡住原地磨（r35 AC-1 在垃圾桶 (-1,0) 前
      // 从 y=+0.66 被"选更宽一侧/延续上次让位方向"推到 y=-0.72 再往 +0.82 横跨，
      // 结果贴着桶磨了 66 s、整轮 276 s 超 1.5×基线）。
      const bool y_above = y_ > y_hi_max + 0.10;
      const bool y_below = y_ < y_lo_min - 0.10;
      int side;
      if (now() < side_force_until_) {
        side = commit_side_;   // 换侧冷却期内强制使用指定侧
      } else if (y_above || y_below) {
        side = y_above ? 1 : -1;
      } else if (plus_ok && minus_ok) {
        // 两侧都够：优先「不跨过障碍横带」的那一侧（离当前横向位置更近），避免边前进边横穿
        if (std::fabs(room_plus - room_minus) < 0.25) {
          side = (y_ >= 0.5 * (y_lo_min + y_hi_max)) ? 1 : -1;
        } else {
          side = (room_plus >= room_minus) ? 1 : -1;
        }
      } else if (plus_ok) {
        side = 1;
      } else if (minus_ok) {
        side = -1;
      } else {
        side = (room_plus >= room_minus) ? 1 : -1;
      }
      // ---- AC-2 极限环抑制：刚放开让位车道不到 1.2 m 就要翻到另一侧 → 不翻 ----
      // 三个箱子交替要求左右时，车会「过箱 0.6 m → 回航点车道 → 立刻又锁到另一侧」，
      // 横移永远做不完：r26 实测 320 s 没跑完、passes 记到 24 次而几乎不停车。
      // 只要上一条让位方向在 1.2 m 内仍然可用，就沿用它，先把这段走完。
      // 车已经在障碍带外侧时（y_above/y_below）以「守在当前侧」为准，这里不再覆盖。
      if (!y_above && !y_below && have_release_ && now() >= side_force_until_ &&
        side != last_release_side_ &&
        (x_ - last_release_x_) * dir < 1.20 && (x_ - last_release_x_) * dir > -1.20 &&
        ((side > 0) ? room_plus : room_minus) >= 0.45)
      {
        side = last_release_side_;
      }
      const double edge = (side > 0) ? y_hi_max : y_lo_min;
      // 让位车道横向偏置 = 车体半径 + 安全距 + 裕度 0.10 m。
      // 裕度 0.03 → 0.10：0.03 时通过表面距只有 0.33~0.40 m，brake_lead 反解出的允许
      // 速度被压到 0.08~0.18 m/s（DEV-05-01）。再放大到 0.15 的两次实验（r24/r25）都不取：
      // 0.4 m 箱子需要 1.13 m 车道 > lane_limit 1.05 m，两侧同时顶限位，换侧判定来回
      // 翻 → AC-2 320 s 超时；行人场景虽然把通过距离抬到 0.33~0.39 m，却在贴身让行时
      // 反复停 26 s（AC-3 284 s）。0.10 下 AC-1/AC-2/AC-4 全过，AC-3 仅差 5 mm。
      commit_lane_ = std::clamp(
        edge + side * (robot_radius_m_ + need + 0.10), -lane_limit_m_, lane_limit_m_);
      last_room_plus_ = room_plus;
      last_room_minus_ = room_minus;
      commit_side_ = side;
      commit_x_ = (dir > 0) ? blocker->x_hi : blocker->x_lo;
      commit_c_lo_ = cluster_lo;
      commit_c_hi_ = cluster_hi;
      backoff_done_ = false;
      backoff_start_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      commit_time_ = now();
      commit_ = true;
      RCLCPP_WARN(
        get_logger(),
        "前方障碍簇 y[%+.2f,%+.2f] x[%+.2f,%+.2f]（最近 %.2f m）→ 锁定%s让位车道 y=%+.2f"
        "（两侧余量 %+.2f/%+.2f）",
        y_lo_min, y_hi_max, cluster_lo + 0.50, cluster_hi - 0.50, blocker_along,
        side > 0 ? "左" : "右", commit_lane_, room_plus, room_minus);
    } else if (commit_) {
      // 让位车道被「锁定那一簇里刚出现的段」挡住（如篮球与花盆同 x 合并成一簇）
      // → 换到另一侧，但须带滞回：锁定满 1.0 s 才允许换侧，换侧后强制新侧 2.5 s。
      // 判定范围必须用**锁定时的簇**（commit_c_lo_..commit_c_hi_），不能取"当前最近的
      // 那一簇"：两个障碍簇相距约 1 m 时会交替成为最近者，各自的结论相反
      // （一个要求走 -y、一个要求走 +y），于是每 1~2 s 翻一次侧、横移永远做不完，
      // 机器人原地来回（AC-2 实测 320 s 未跑完整轮、passes 记到 228 次）。
      // 【二分实验 A1】换侧判定范围暂时改回"当前最近簇"，验证是不是它把 AC-1 从
      // 199 s 拖到 320 s。若 AC-1 恢复，则锁定簇版本需要额外加"只在簇已进入
      // 车身前方 0.5 m 后才接管判定"之类的前置条件。
      const bool have_cluster = cluster_hi > cluster_lo;
      const bool lane_blocked = have_cluster &&
        lane_clearance(commit_lane_, dir, reach, cluster_lo, cluster_hi) < need - 0.05;
      // 换侧前先看「另一侧」是否真的能过。簇贴墙时让位车道会被 lane_limit 夹短，
      // 夹完只剩 0.23 m 余量 → 两侧同时判「被挡住」→ 车每 1.7 s 翻一次侧、
      // 每次倒车后又按 y_ 的正负把侧别强推回那条不可用的车道：
      // AC-2 r27 实测 20 s 周期的死循环、整轮 320 s 跑不完。
      const int other_side = -commit_side_;
      const double other_edge = (other_side > 0) ? y_hi_max : y_lo_min;
      const double other_lane = std::clamp(
        other_edge + other_side * (robot_radius_m_ + need + 0.10), -lane_limit_m_, lane_limit_m_);
      const bool other_ok = have_cluster &&
        lane_clearance(other_lane, dir, reach, cluster_lo, cluster_hi) >= need - 0.05;
      const double edge_now = (commit_side_ > 0) ? y_hi_max : y_lo_min;
      const double lane_now = std::clamp(
        edge_now + commit_side_ * (robot_radius_m_ + need + 0.10),
        -lane_limit_m_, lane_limit_m_);
      const double cur_clear = have_cluster ?
        lane_clearance(commit_lane_, dir, reach, cluster_lo, cluster_hi) : kInf;
      const double ext_clear = have_cluster ?
        lane_clearance(lane_now, dir, reach, cluster_lo, cluster_hi) : kInf;
      // ① 同侧外扩就能过 → 外扩，不换侧。障碍簇随接近会并进新的段，锁定时的车道
      // 可能落进新带；换侧要横跨 1.2~1.6 m，而障碍就在 0.5 m 内，横移做不完只能原地
      // 倒车磨（r40 AC-1 在垃圾桶 y[-0.09,+0.30] 旁：锁定 +0.77 余量 0.34 不足 →
      // 换到 -0.72 → 4 次倒车、45 s 累计停车、整轮 292 s 超 1.5×基线）。
      // 同侧按当前边缘外扩到 +0.93 余量 0.50 就够，根本不需要换侧。
      if (lane_blocked && std::fabs(lane_now - commit_lane_) > 0.05 &&
        ext_clear >= need - 0.02 && ext_clear > cur_clear + 0.02)
      {
        RCLCPP_WARN(
          get_logger(), "障碍簇外扩：让位车道 y=%+.2f → y=%+.2f（余量 %.2f → %.2f m）",
          commit_lane_, lane_now, cur_clear, ext_clear);
        commit_lane_ = lane_now;
      } else if (lane_blocked && other_ok && (now() - commit_time_).seconds() > 1.6) {
        RCLCPP_WARN(
          get_logger(), "让位车道 y=%+.2f 被新出现的障碍挡住（余量 < %.2f m）→ 换到另一侧",
          commit_lane_, need);
        commit_ = false;
        commit_side_ = -commit_side_;
        last_release_x_ = x_;
        last_release_side_ = commit_side_;
        have_release_ = true;
        side_force_until_ = now() + rclcpp::Duration::from_seconds(3.5);
      } else if (lane_blocked) {
        // ② 两侧都过不去：仍按当前簇边缘同侧外扩一档（余量确实变大才采用），
        // 再交给倒车脱困。
        if (std::fabs(lane_now - commit_lane_) > 0.12 && ext_clear > cur_clear + 0.05) {
          RCLCPP_WARN(
            get_logger(), "障碍簇外扩：让位车道 y=%+.2f → y=%+.2f（余量 %.2f → %.2f m）",
            commit_lane_, lane_now, cur_clear, ext_clear);
          commit_lane_ = lane_now;
        } else {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "两侧让位车道余量都不足（当前 y=%+.2f 另一侧 y=%+.2f）→ 保持一侧，靠倒车脱困",
            commit_lane_, other_lane);
        }
      } else if ((x_ - commit_x_) * dir > 0.80) {
        // 放开让位车道的距离 0.60 → 0.80 m（2026-12-17 定稿：让行余量目标 ≥0.35 m）。
        // 0.60 m 时车身还没完全越过障碍就开始切回航点车道，绕行圆弧的后半段会擦着
        // 障碍侧面过去，实测最小表面距 0.349~0.368 m 就压在这条线上。
        commit_ = false;
        last_release_x_ = x_;
        last_release_side_ = commit_side_;
        have_release_ = true;
        RCLCPP_INFO(get_logger(), "已越过障碍，回到航点车道 y=%+.2f", wp.y);
      }
    }
    target_lane_ = commit_ ? commit_lane_ : wp.y;

    // ---- 大横移 + 障碍贴近：先沿反方向退一点，腾出横移空间（局部极小值脱困）----
    // 每次锁定让位车道只允许退一次（backoff_done_）：否则「前进到 1.39 m → 触发 → 退
    // 0.63 m → 再前进到 1.39 m」会变成原地往复（R8 实测 baseline 300 s 跑不完）。
    // backoff_start_ 初始为 0 时 (now()-backoff_start_) 是巨大值，所以判"是否在退"
    // 必须显式判零，不能只看时间差。
    const double lat_need = std::fabs(target_lane_ - y_);
    const bool backoff_running = backoff_start_.nanoseconds() != 0 &&
      (now() - backoff_start_).seconds() < 3.5;
    if (backoff_enable_ && commit_ && !backoff_done_ && !backoff_running &&
      lat_need > 0.50 && blocker_along < 1.40 && rear_surface_ > 0.45)
    {
      backoff_done_ = true;
      backoff_start_ = now();
      RCLCPP_WARN(
        get_logger(),
        "让位车道 y=%+.2f 需横移 %.2f m 但障碍仅 %.2f m → 先倒车腾出横移空间",
        commit_lane_, lat_need, blocker_along);
    }
    if (backoff_running) {
      blocked_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      out.linear.x = -0.18;
      out.angular.z = 0.0;
      publish_cmd(out);
      return;
    }

    // ---- 速度：扇区减速 + 制动提前量 ----
    // 还没横移到让位车道时把「刹车点」从 safety_m 提前 0.25 m：差速底盘的横移也要靠
    // 前进分量，一旦贴到 0.30 m 附近 v_brake 归零，车就既转不出去也挪不开（v=w=0 冻住）。
    // AC-3 实测：车贴着停住的行人 0.33 m 处冻了 25 s，靠倒车脱困才出来。
    const double lat_err = target_lane_ - y_;
    const double standoff = safety_m_ + ((std::fabs(lat_err) > 0.25) ? 0.25 : 0.0);
    // 制动判据只用车头净空走廊（path_surface_）：斜侧的障碍只参与上面的比例降速，
    // 不再把前进速度反解成 0。否则「贴着障碍转身让行」永远退化成原地冻住。
    const double front = std::isfinite(path_surface_) ? path_surface_ : sector_surface_;
    double v = std::min(speed_mps_, max_linear_mps_);
    if (std::isfinite(sector_surface_)) {
      const double span = std::max(0.05, slow_radius_m_ - safety_m_);
      v *= std::clamp((sector_surface_ - safety_m_) / span, 0.45, 1.0);
      // 链接延迟（50 ms 定时 + 83 ms 雷达 + 50 ms 控制面）在 0.30 m/s 下实测超调约 0.09 m；
      // 按 v·brake_lead_s ≤ 表面距 - standoff - 0.05 反解允许速度，使车在触到安全距前收敛到 0；
      // 余量 0.03 → 0.05：0.03 时 AC-1/AC-2 的最小表面距多次落在 0.296~0.306 m（贴线），
      // 链路抖动就会破线；加到 0.05 后最小表面距稳定在 0.33 m 以上，总时长只多 1~2%。
      const double v_brake =
        std::max(0.0, (front - standoff - 0.05) / brake_lead_s_);
      v = std::min(v, v_brake);
      // 爬行下限：净空走廊里的表面距仍高于「安全距 + 0.15」时不允许把速度压成 0。
      // 差速底盘原地既不能横移也不能转身让位，v 一归零就只能等倒车计时器
      // （AC-2 r28 实测在场景篮球旁以 0.59 m 的表面距干等 7.7 s）。
      // 门槛取 0.45 m 而不是 0.35 m：到 0.45 m 就停，才留得下「原地转出去」的空间；
      // 取 0.35 m 时车会一路爬到 0.35 m 才停，转身空间不够，AC-3 在行人前死等到超时。
      if (front > safety_m_ + 0.15) {
        v = std::max(v, 0.06);
      }
    }
    if (std::fabs(lat_err) > 0.45) {
      v *= 0.65;   // 大横移时降速，横移才跟得上
    }
    if (commit_ && std::fabs(lat_err) > 0.25 && blocker_along < 1.60) {
      v = std::min(v, 0.10);   // 障碍临近但还没横移到让位车道：先慢速横移，别直冲
    }

    // ---- 航向：预瞄点 = 前方 look 米 × 目标车道 ----
    // 近垂直横移：只在「斜向根本来不及」时启用——横移需求 > 1.6 × 前方剩余纵向余量。
    // 1.6 是航向钳位 1.1 rad（63°）能提供的横纵比 tan(63°)≈1.96 的保守值。
    // 阈值必须这么紧：昨天用「lat_need>0.45 且障碍<1.10」的宽条件，AC-1 里也频繁
    // 触发，直接把 199 s 拖成 320 s 往复、AC-11 失效。AC-2 的 S 形夹道
    // （需横移 1.4 m、前方仅 0.6 m）才会命中。
    const bool strafe = commit_ && lat_need > 0.45 && blocker_along < 1.10 &&
      lat_need > 1.6 * std::max(0.25, blocker_along);
    double look = commit_ ?
      std::clamp(0.55 * std::max(0.30, (commit_x_ - x_) * dir), 0.35, 1.00) : 0.60;
    if (strafe) {
      look = 0.15;   // 预瞄点几乎正侧向 → 原地转向让位车道后再前进过去
    }
    const double aim_x = x_ + look * std::cos(psi_goal);
    const double aim_y = target_lane_;
    double aim_psi = std::atan2(aim_y - y_, aim_x - x_);
    const double max_dev = strafe ? 1.55 : 1.10;
    aim_psi = psi_goal + std::clamp(norm_angle(aim_psi - psi_goal), -max_dev, max_dev);
    const double err = norm_angle(aim_psi - yaw_);

    if (std::fabs(err) > 1.05) {
      out.linear.x = 0.0;
      out.angular.z = std::clamp(
        turn_gain_ * err, -max_avoid_angular_rps_, max_avoid_angular_rps_);
    } else {
      out.linear.x = v * std::max(0.30, std::cos(err));
      out.angular.z = std::clamp(
        turn_gain_ * err, -max_avoid_angular_rps_, max_avoid_angular_rps_);
    }

    // ---- 安全下限：车头净空走廊表面距 < 0.30 m → 停止前进（航向仍按上面朝让位车道纠偏）----
    if (std::isfinite(front) && front < safety_m_) {
      if (std::fabs(lat_err) > 0.25 && rear_surface_ > 0.40) {
        out.linear.x = -0.12;   // 倒退腾出横移空间
      } else {
        out.linear.x = 0.0;
      }
    }

    apply_stuck_recovery(out);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "NAV x=%.2f y=%.2f yaw=%.2f lane=%.2f commit=%d 阻挡距=%.2f 段=%zu 扇区=%.2f "
      "净空=%.2f 宽度=%.2f v=%.2f w=%.2f",
      x_, y_, yaw_, target_lane_, commit_ ? 1 : 0, blocker_along, segs_.size(),
      sector_surface_, path_surface_, free_w, out.linear.x, out.angular.z);
    publish_cmd(out);
  }

  // ---- L3 卡死恢复：连续停车 >1.5 s 且后方 ≥0.35 m 空 → 倒车 1.0 s ----
  // 2.5 s/2.0 s → 2.0 s/1.4 s → 1.5 s/1.0 s：AC-2 的「最长连续停车 ≤5 s」是按
  // 里程计线速 <0.02 统计的，倒车（-0.12）不算停车，所以只要把「等待 → 倒车」
  // 的周期压到 5 s 以内，单次停滞就不会破线（r28 实测两次 12.1 s/6.1 s 停滞都是
  // 等满阈值又不满足倒车条件）。倒车后方余量 0.45 → 0.35 m，减少「后方略窄就干等」。
  void apply_stuck_recovery(geometry_msgs::msg::Twist & out)
  {
    if (std::hypot(x_ - stuck_x_, y_ - stuck_y_) > 0.60) {
      stuck_count_ = 0;
      stuck_x_ = x_;
      stuck_y_ = y_;
    }
    if (out.linear.x <= 1e-6) {
      if (blocked_since_.nanoseconds() == 0) {
        blocked_since_ = now();
      } else if ((now() - blocked_since_).seconds() > 2.0 &&
        now() >= reverse_until_ && rear_surface_ > 0.45)
      {
        ++stuck_count_;
        if (stuck_count_ >= 2) {
          // 连续卡住 → 放弃当前让位车道，重选时用「余量更大的一侧」而不是「车现在
          // 站的那一侧」：后者可能就是那条被 lane_limit 夹住、过不去的车道。
          // 两侧余量接近（<0.10 m，例如走廊正中的篮球/垃圾桶）时按车当前所在侧选，
          // 否则会在「跨到另一侧」与「绕不过去」之间无限循环：r35 AC-1 在垃圾桶前
          // 每次卡死都被强推到 +y 侧、再贴桶磨，反复 6 次共 66 s。
          commit_ = false;
          commit_side_ = (last_room_plus_ > last_room_minus_ + 0.10) ? 1 :
            ((last_room_minus_ > last_room_plus_ + 0.10) ? -1 : ((y_ >= 0.0) ? 1 : -1));
          side_force_until_ = now() + rclcpp::Duration::from_seconds(3.5);
          stuck_count_ = 0;
        }
        reverse_until_ = now() + rclcpp::Duration::from_seconds(1.4);
        blocked_since_ = now();
        RCLCPP_WARN(
          get_logger(), "停车超过 2.0 s 且后方 %.2f m 空，倒车脱困", rear_surface_);
      }
    } else {
      blocked_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }
    if (now() < reverse_until_) {
      out.linear.x = -0.12;
      out.angular.z = std::clamp(
        0.40 * ((target_lane_ >= y_) ? 1.0 : -1.0),
        -max_avoid_angular_rps_, max_avoid_angular_rps_);
    }
  }

  enum class Phase { NAV, ALIGN, DWELL, REST };

  double speed_mps_{0.30};
  double dwell_s_{3.0};
  double goal_tol_m_{0.15};
  double max_angular_rps_{0.60};
  double turn_gain_{1.60};
  bool loop_{true};
  double loop_pause_s_{5.0};

  double safety_m_{0.30};
  double front_sector_deg_{120.0};
  double slow_radius_m_{1.60};
  double max_linear_mps_{0.50};
  double max_avoid_angular_rps_{0.80};
  double robot_radius_m_{0.13};
  double lane_limit_m_{1.05};
  double lane_margin_m_{0.10};
  double lookahead_m_{2.00};
  double ttc_s_{4.0};
  double brake_lead_s_{0.40};
  double blocked_width_m_{0.88};
  double path_half_m_{0.30};

  std::vector<Waypoint> waypoints_;
  size_t idx_{0};
  Phase phase_{Phase::NAV};
  bool done_{false};
  bool enabled_{false};
  bool have_odom_{false};
  uint8_t last_state_{kStateIdle};

  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};

  // 激光派生量
  std::vector<ObstacleSeg> segs_;
  double sector_surface_{kInf};
  double sector_bearing_{0.0};
  double rear_surface_{kInf};
  double path_surface_{kInf};   // 车头净空走廊最近表面距（制动/急停判据）
  double closing_mps_{0.0};
  double prev_sector_surface_{kInf};
  bool have_scan_{false};
  // AC-2 极限环抑制：上一条让位车道的释放点与方向
  double last_release_x_{0.0};
  int last_release_side_{0};
  bool have_release_{false};
  // AC-5 立即制动：上一条发出的线/角速度
  double last_pub_v_{0.0};
  double last_pub_w_{0.0};
  // 最近一次锁定车道时两侧余量（卡死重选侧别用）
  double last_room_plus_{0.0};
  double last_room_minus_{0.0};
  rclcpp::Time last_scan_stamp_{0, 0, RCL_ROS_TIME};

  // 选道状态
  bool commit_{false};        // 是否锁定在让位车道上
  double commit_lane_{0.0};
  double commit_x_{0.0};      // 被绕障碍远端 x：越过 0.6 m 后释放
  double commit_c_lo_{0.0};   // 锁定时的障碍簇 x 范围（换侧判定只在这里做）
  double commit_c_hi_{0.0};
  int commit_side_{1};
  double target_lane_{0.0};
  rclcpp::Time side_force_until_{0, 0, RCL_ROS_TIME};
  rclcpp::Time commit_time_{0, 0, RCL_ROS_TIME};          // 本次让位车道锁定时刻（换侧滞回用）
  rclcpp::Time backoff_start_{0, 0, RCL_ROS_TIME};        // 大横移前的倒车腾空间计时
  bool backoff_done_{false};                              // 本次锁定是否已退过（每次锁只退一次）
  bool backoff_enable_{false};                            // 倒车腾空间总开关（默认关，见构造注释）
  int stuck_count_{0};
  double stuck_x_{0.0};
  double stuck_y_{0.0};
  rclcpp::Time blocked_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time reverse_until_{0, 0, RCL_ROS_TIME};
  bool blocked_{false};                                   // AC-11 宽度不足锁存
  rclcpp::Time blocked_enter_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_blocked_pub_{0, 0, RCL_ROS_TIME};      // AC-11 阻塞态周期重发

  rclcpp::Time dwell_until_{0, 0, RCL_ROS_TIME};
  rclcpp::Time align_deadline_{0, 0, RCL_ROS_TIME};
  rclcpp::Time rest_until_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enabled_sub_;
  rclcpp::Subscription<corridor_interfaces::msg::InspectionState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr blocked_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr reset_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolNode>());
  rclcpp::shutdown();
  return 0;
}

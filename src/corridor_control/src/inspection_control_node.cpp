// 巡检控制面节点（T-0007）
// 职责：服务 + 状态机 + 限幅 + 心跳看门狗 + 急停 + 状态广播。
// 设计见 docs/CONTROL.md，冻结接口见 docs/INTERFACES.md §8。
// 原则：控制面不自己开车——运动由 patrol（自动，尚未实现）或 /cmd_vel（手动）执行；
//       本节点是 /cmd_vel 的唯一发布者。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"

#include "corridor_interfaces/msg/inspection_state.hpp"
#include "corridor_interfaces/srv/emergency_stop.hpp"
#include "corridor_interfaces/srv/inspection_command.hpp"

using namespace std::chrono_literals;

using InspectionState = corridor_interfaces::msg::InspectionState;
using InspectionCommand = corridor_interfaces::srv::InspectionCommand;
using EmergencyStop = corridor_interfaces::srv::EmergencyStop;

namespace
{
// InspectionState.state
constexpr uint8_t ST_IDLE = 0;
constexpr uint8_t ST_RUNNING = 1;
constexpr uint8_t ST_PAUSED = 2;
constexpr uint8_t ST_DONE = 3;
constexpr uint8_t ST_FAULT = 4;
constexpr uint8_t ST_MANUAL = 5;

// 自动巡检链路超过该时长没收到 /patrol/cmd_vel 即回零
constexpr double kPatrolCmdHoldS = 0.50;

// InspectionCommand.command
constexpr uint8_t CMD_START = 0;
constexpr uint8_t CMD_PAUSE = 1;
constexpr uint8_t CMD_RESUME = 2;
constexpr uint8_t CMD_STOP = 3;
constexpr uint8_t CMD_RESET = 4;
constexpr uint8_t CMD_SET_SPEED = 5;
constexpr uint8_t CMD_ENTER_MANUAL = 6;
constexpr uint8_t CMD_EXIT_MANUAL = 7;

// CONTROL.md §3 互斥条款：持有者 10 s 无操作（无命令且无心跳）自动释放并停车
constexpr double kLeaseTimeoutS = 10.0;
// 手动速度指令有效期：超过该时长未刷新即视为松开按键（发布零速）
constexpr double kManualCmdHoldS = 0.5;
// SET_SPEED / ENTER_MANUAL 的允许区间（CONTROL.md §2.1）
constexpr double kMinSpeed = 0.10;
constexpr double kMaxSpeed = 0.50;
}  // namespace

class InspectionControl : public rclcpp::Node
{
public:
  InspectionControl()
  : Node("inspection_control")
  {
    // ---- 冻结参数（键名见 docs/INTERFACES.md §8）----
    max_linear_ = declare_parameter<double>("control.max_linear_mps", 0.50);
    default_speed_ = declare_parameter<double>("control.default_speed_mps", 0.30);
    max_angular_ = declare_parameter<double>("control.max_angular_rps", 0.80);
    watchdog_s_ = declare_parameter<double>("control.watchdog_s", 1.50);
    estop_hold_s_ = declare_parameter<double>("control.estop_hold_s", 0.50);
    sim_only_ = declare_parameter<bool>("control.sim_only", true);
    total_notices_ = declare_parameter<int>("control.total_notices", 4);

    if (default_speed_ > max_linear_) {
      default_speed_ = max_linear_;
    }
    speed_limit_ = std::clamp(default_speed_, kMinSpeed, kMaxSpeed);

    // ---- QoS：状态与开关量用 transient_local，新连接可立刻拿到当前值 ----
    rclcpp::QoS latched(rclcpp::KeepLast(1));
    latched.reliable().transient_local();

    state_pub_ = create_publisher<InspectionState>("/inspection/state", latched);
    enabled_pub_ = create_publisher<std_msgs::msg::Bool>("/inspection/enabled", latched);
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    // RESET 事件（D-055）：nav_bridge（清目标队列 + 回起点）、odom_path_publisher（清轨迹）、
    // patrol（清任务）都订阅这一条，保证网页点「重置」只发一次命令就能全链路生效。
    // 用 volatile（不用 latched）：这是"一次性动作"而非状态，节点晚启动不应被补发导致车体突然回位。
    reset_pub_ = create_publisher<std_msgs::msg::Empty>("/inspection/reset", rclcpp::QoS(10));

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/control/cmd_vel", rclcpp::QoS(10),
      std::bind(&InspectionControl::on_manual_cmd, this, std::placeholders::_1));
    heartbeat_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/control/heartbeat", rclcpp::QoS(10),
      std::bind(&InspectionControl::on_heartbeat, this, std::placeholders::_1));
    // 自动巡检速度入口（D-035）：patrol 发 /patrol/cmd_vel，本节点在 RUNNING 下限幅转发，
    // /cmd_vel 仍只有本节点一个发布者。
    patrol_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/patrol/cmd_vel", rclcpp::QoS(1),
      std::bind(&InspectionControl::on_patrol_cmd, this, std::placeholders::_1));
    // AC-11（D-041）：可通行宽度不足的阻塞上报，写进 state.detail 的 blocked
    patrol_blocked_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/patrol/blocked", latched,
      std::bind(&InspectionControl::on_patrol_blocked, this, std::placeholders::_1));

    command_srv_ = create_service<InspectionCommand>(
      "/inspection/command",
      std::bind(&InspectionControl::on_command, this,
                std::placeholders::_1, std::placeholders::_2));
    estop_srv_ = create_service<EmergencyStop>(
      "/inspection/estop",
      std::bind(&InspectionControl::on_estop, this,
                std::placeholders::_1, std::placeholders::_2));

    // ---- sim_only 保护：非仿真环境必须显式置 false，否则报 FAULT 并拒绝一切 ----
    bool sim_time = false;
    if (has_parameter("use_sim_time")) {
      sim_time = get_parameter("use_sim_time").as_bool();
    }
    if (sim_only_ && !sim_time) {
      sim_violation_ = true;
      state_ = ST_FAULT;
      detail_ = "sim_only";
      RCLCPP_ERROR(get_logger(),
                   "control.sim_only=true 但 use_sim_time=false，节点拒绝执行命令（FAULT）");
    }

    const auto t0 = now();
    last_heartbeat_ = t0;
    last_activity_ = t0;
    manual_cmd_stamp_ = t0;
    // 必须初始化：默认构造的 rclcpp::Time 是 SYSTEM_TIME，与 use_sim_time 的 now() 相减
    // 会抛 "can't subtract times with different time sources" 并让进程 SIGABRT（T-0008 发现）
    patrol_cmd_stamp_ = t0;

    state_timer_ = create_wall_timer(100ms, std::bind(&InspectionControl::on_state_timer, this));
    cmd_timer_ = create_wall_timer(50ms, std::bind(&InspectionControl::on_cmd_timer, this));

    publish_enabled();
    publish_state();

    rclcpp::on_shutdown([this]() {
      // 停机兜底：最后一帧零速 + 撤销自动运行许可
      publish_zero();
      enabled_ = false;
      publish_enabled();
      RCLCPP_INFO(get_logger(), "控制面退出：已发零速并置 /inspection/enabled=false");
    });

    RCLCPP_INFO(get_logger(),
                "巡检控制面就绪：max_linear=%.2f default=%.2f max_angular=%.2f watchdog=%.2f",
                max_linear_, default_speed_, max_angular_, watchdog_s_);
  }

private:
  // ---------------- 定时器 ----------------

  void on_state_timer()
  {
    const auto t = now();

    // 看门狗：仅手动模式，心跳超时立即零速并退出手动
    if (state_ == ST_MANUAL) {
      if ((t - last_heartbeat_).seconds() > watchdog_s_) {
        manual_linear_ = 0.0;
        manual_angular_ = 0.0;
        publish_zero();
        state_ = ST_IDLE;
        mode_ = "idle";
        detail_ = "watchdog";
        set_enabled(false);
        client_id_.clear();
        RCLCPP_WARN(get_logger(), "心跳超时 %.2fs，退出手动并零速（detail=watchdog）", watchdog_s_);
      }
    }

    // 控制权租约：10 s 无命令且无心跳 → 释放并停车
    if (!client_id_.empty() && (t - last_activity_).seconds() > kLeaseTimeoutS) {
      manual_linear_ = 0.0;
      manual_angular_ = 0.0;
      publish_zero();
      client_id_.clear();
      detail_ = "lease_timeout";
      if (state_ != ST_FAULT) {
        state_ = ST_IDLE;
        mode_ = "idle";
      }
      set_enabled(false);
      RCLCPP_WARN(get_logger(), "控制权租约超时 %.1fs，已释放并停车", kLeaseTimeoutS);
    }

    publish_state();
  }

  void on_cmd_timer()
  {
    geometry_msgs::msg::Twist out;  // 默认全零
    if (!estop_) {
      if (state_ == ST_MANUAL && (now() - manual_cmd_stamp_).seconds() <= kManualCmdHoldS) {
        out.linear.x = manual_linear_;
        out.angular.z = manual_angular_;
      } else if (state_ == ST_RUNNING &&
        (now() - patrol_cmd_stamp_).seconds() <= kPatrolCmdHoldS)
      {
        // 自动巡检：patrol 的请求已限幅，这里直接转发；超时即回零（patrol 退出也不会跑飞）
        out.linear.x = patrol_linear_;
        out.angular.z = patrol_angular_;
      }
    }
    cmd_vel_pub_->publish(out);
  }

  // ---------------- 订阅回调 ----------------

  void on_manual_cmd(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    // 急停期间一律丢弃；非手动模式忽略手动速度请求
    if (estop_ || state_ != ST_MANUAL) {
      return;
    }
    const double lim = std::min(speed_limit_, max_linear_);
    manual_linear_ = std::clamp(static_cast<double>(msg->linear.x), -lim, lim);
    manual_angular_ = std::clamp(static_cast<double>(msg->angular.z), -max_angular_, max_angular_);
    manual_cmd_stamp_ = now();
    last_activity_ = now();
  }

  void on_heartbeat(const std_msgs::msg::Empty::SharedPtr /*msg*/)
  {
    last_heartbeat_ = now();
    last_activity_ = now();
  }

  // 自动巡检速度（D-035）：只在 RUNNING 下生效，限幅规则与手动一致
  void on_patrol_cmd(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (estop_) {
      return;
    }
    const double lim = std::min(speed_limit_, max_linear_);
    patrol_linear_ = std::clamp(static_cast<double>(msg->linear.x), -lim, lim);
    patrol_angular_ = std::clamp(static_cast<double>(msg->angular.z), -max_angular_, max_angular_);
    patrol_cmd_stamp_ = now();
  }

  // AC-11（D-041）：可通行宽度不足 → state.detail 以 blocked 开头
  void on_patrol_blocked(const std_msgs::msg::Bool::SharedPtr msg)
  {
    patrol_blocked_ = msg->data;
  }

  // ---------------- 服务回调 ----------------

  void on_command(
    const std::shared_ptr<InspectionCommand::Request> req,
    std::shared_ptr<InspectionCommand::Response> res)
  {
    res->accepted = false;
    res->state = state_;
    res->message.clear();

    if (sim_violation_) {
      res->message = "busy";
      return;
    }

    // 急停生效期间除「解除急停」外拒绝一切命令
    if (estop_) {
      res->message = "estop";
      return;
    }

    // 急停已解除但仍在 FAULT：只接受 STOP 回 IDLE
    if (state_ == ST_FAULT) {
      if (req->command == CMD_STOP) {
        stop_to_idle();
        res->accepted = true;
      } else {
        res->message = "estop";
      }
      res->state = state_;
      return;
    }

    // 单客户端互斥：持有者之外一律 busy
    if (!client_id_.empty() && req->client_id != client_id_) {
      res->message = "busy";
      return;
    }

    switch (req->command) {
      case CMD_START: {
        if (state_ == ST_RUNNING) {
          res->message = "already_running";
          break;
        }
        if (state_ != ST_IDLE && state_ != ST_DONE) {
          res->message = "busy";
          break;
        }
        // 自动巡检的可执行性由 patrol 是否订阅 /inspection/enabled 决定（诚实反馈）
        if (count_subscribers("/inspection/enabled") == 0) {
          res->message = "patrol_unavailable";
          break;
        }
        acquire(req->client_id);
        state_ = ST_RUNNING;
        mode_ = "auto";
        speed_limit_ = std::clamp(default_speed_, kMinSpeed, kMaxSpeed);
        progress_ = 0.0f;
        detail_.clear();
        set_enabled(true);
        res->accepted = true;
        break;
      }
      case CMD_PAUSE: {
        if (state_ != ST_RUNNING) {
          res->message = "busy";
          break;
        }
        state_ = ST_PAUSED;
        set_enabled(false);
        publish_zero();
        res->accepted = true;
        break;
      }
      case CMD_RESUME: {
        if (state_ != ST_PAUSED) {
          res->message = "busy";
          break;
        }
        state_ = ST_RUNNING;
        set_enabled(true);
        res->accepted = true;
        break;
      }
      case CMD_STOP: {
        stop_to_idle();
        res->accepted = true;
        break;
      }
      case CMD_RESET: {
        if (state_ != ST_IDLE && state_ != ST_DONE) {
          res->message = "busy";
          break;
        }
        progress_ = 0.0f;
        recognized_ = 0;
        detail_.clear();
        // D-055：通知下游执行真正的"重置"——小车回起点、路径点/轨迹清空
        reset_pub_->publish(std_msgs::msg::Empty());
        res->accepted = true;
        break;
      }
      case CMD_SET_SPEED: {
        const double v = static_cast<double>(req->speed_limit_mps);
        if (!std::isfinite(v)) {
          res->message = "invalid_speed";
          break;
        }
        // 越界按边界裁剪，不报错（CONTROL.md §2.1）
        speed_limit_ = std::clamp(v, kMinSpeed, kMaxSpeed);
        res->accepted = true;
        break;
      }
      case CMD_ENTER_MANUAL: {
        if (state_ != ST_IDLE && state_ != ST_DONE) {
          res->message = "busy";
          break;
        }
        acquire(req->client_id);
        state_ = ST_MANUAL;
        mode_ = "manual";
        const double v = static_cast<double>(req->speed_limit_mps);
        speed_limit_ = std::isfinite(v) && v > 0.0
          ? std::clamp(v, kMinSpeed, kMaxSpeed)
          : std::clamp(default_speed_, kMinSpeed, kMaxSpeed);
        manual_linear_ = 0.0;
        manual_angular_ = 0.0;
        last_heartbeat_ = now();
        res->accepted = true;
        break;
      }
      case CMD_EXIT_MANUAL: {
        if (state_ != ST_MANUAL) {
          res->message = "busy";
          break;
        }
        manual_linear_ = 0.0;
        manual_angular_ = 0.0;
        publish_zero();
        state_ = ST_IDLE;
        mode_ = "idle";
        detail_.clear();
        client_id_.clear();
        set_enabled(false);
        res->accepted = true;
        break;
      }
      default:
        res->message = "busy";
        break;
    }

    if (res->accepted) {
      last_activity_ = now();
    }
    res->state = state_;

    RCLCPP_INFO(get_logger(), "命令 %u client=%s → accepted=%s state=%u message=%s",
                static_cast<unsigned>(req->command), req->client_id.c_str(),
                res->accepted ? "true" : "false",
                static_cast<unsigned>(res->state), res->message.c_str());
  }

  void on_estop(
    const std::shared_ptr<EmergencyStop::Request> req,
    std::shared_ptr<EmergencyStop::Response> res)
  {
    res->accepted = false;
    res->estop = estop_;
    res->message.clear();

    if (req->engage) {
      estop_ = true;
      state_ = ST_FAULT;
      detail_ = "estop";
      manual_linear_ = 0.0;
      manual_angular_ = 0.0;
      publish_zero();
      set_enabled(false);
      res->accepted = true;
      RCLCPP_WARN(get_logger(), "急停生效（client=%s），持续零速", req->client_id.c_str());
    } else {
      if (estop_) {
        estop_ = false;
        detail_ = "estop";
        RCLCPP_WARN(get_logger(), "急停解除（client=%s），仍需 STOP 回到 IDLE", req->client_id.c_str());
      }
      res->accepted = true;
    }

    last_activity_ = now();
    res->estop = estop_;
    res->message = estop_ ? "estop" : "";
  }

  // ---------------- 内部工具 ----------------

  void acquire(const std::string & client)
  {
    client_id_ = client;
    last_activity_ = now();
  }

  void stop_to_idle()
  {
    manual_linear_ = 0.0;
    manual_angular_ = 0.0;
    publish_zero();
    state_ = ST_IDLE;
    mode_ = "idle";
    progress_ = 0.0f;
    detail_.clear();
    set_enabled(false);
    client_id_.clear();
  }

  void publish_zero()
  {
    geometry_msgs::msg::Twist zero;
    cmd_vel_pub_->publish(zero);
  }

  void set_enabled(bool value)
  {
    if (enabled_ == value) {
      return;
    }
    enabled_ = value;
    publish_enabled();
  }

  void publish_enabled()
  {
    std_msgs::msg::Bool msg;
    msg.data = enabled_;
    enabled_pub_->publish(msg);
  }

  void publish_state()
  {
    InspectionState msg;
    msg.header.stamp = now();
    msg.header.frame_id = "";
    msg.state = state_;
    msg.mode = mode_;
    msg.speed_limit_mps = static_cast<float>(speed_limit_);
    msg.progress = (state_ == ST_RUNNING || state_ == ST_PAUSED) ? progress_ : 0.0f;
    msg.recognized = recognized_;
    msg.total = static_cast<uint8_t>(std::clamp(total_notices_, 0, 255));
    msg.estop = estop_;
    msg.detail = patrol_blocked_ ? std::string("blocked: no passable width") : detail_;
    state_pub_->publish(msg);
  }

  // ---------------- 成员 ----------------

  double max_linear_{0.50};
  double default_speed_{0.30};
  double max_angular_{0.80};
  double watchdog_s_{1.50};
  double estop_hold_s_{0.50};
  bool sim_only_{true};
  int total_notices_{4};

  bool sim_violation_{false};
  bool estop_{false};
  bool enabled_{false};
  uint8_t state_{ST_IDLE};
  std::string mode_{"idle"};
  std::string detail_;
  std::string client_id_;
  double speed_limit_{0.30};
  float progress_{0.0f};
  uint8_t recognized_{0};

  double manual_linear_{0.0};
  double manual_angular_{0.0};

  // 自动巡检（D-035）
  double patrol_linear_{0.0};
  double patrol_angular_{0.0};

  rclcpp::Time last_heartbeat_;
  rclcpp::Time last_activity_;
  rclcpp::Time manual_cmd_stamp_;
  rclcpp::Time patrol_cmd_stamp_;

  rclcpp::Publisher<InspectionState>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr reset_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr patrol_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr patrol_blocked_sub_;
  bool patrol_blocked_{false};
  rclcpp::Service<InspectionCommand>::SharedPtr command_srv_;
  rclcpp::Service<EmergencyStop>::SharedPtr estop_srv_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InspectionControl>());
  rclcpp::shutdown();
  return 0;
}

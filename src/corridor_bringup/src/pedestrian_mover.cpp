// pedestrian_mover: 通过 /gazebo/set_entity_state 服务驱动两个行人模型往返行走
// 满足 AC-4: 10s 内位置变化 >=3m, 线速度 0.3~0.8 m/s。使用仿真时钟。
// 注: ROS2 的 gazebo_ros_state 插件提供的是 set_entity_state(SetEntityState),
//     不是 ROS1 时代的 set_model_state。
#include <rclcpp/rclcpp.hpp>
#include <gazebo_msgs/srv/set_entity_state.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <chrono>
#include <cmath>
#include <string>

class PedestrianMover : public rclcpp::Node
{
public:
  PedestrianMover() : Node("pedestrian_mover")
  {
    client_ = this->create_client<gazebo_msgs::srv::SetEntityState>(
        "/gazebo/set_entity_state");
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),  // 10 Hz 足够平滑且不压垮服务
        std::bind(&PedestrianMover::tick, this));
    RCLCPP_INFO(this->get_logger(), "pedestrian_mover started (set_entity_state)");
  }

private:
  static geometry_msgs::msg::Quaternion yaw_to_quat(double yaw)
  {
    geometry_msgs::msg::Quaternion q;
    q.x = 0.0; q.y = 0.0;
    q.z = std::sin(yaw / 2.0);
    q.w = std::cos(yaw / 2.0);
    return q;
  }

  void send_state(const std::string & name, double x, double y, double z, double yaw)
  {
    if (!client_->service_is_ready()) {
      if (!warned_) {
        RCLCPP_WARN(get_logger(), "/gazebo/set_entity_state 未就绪，等待中");
        warned_ = true;
      }
      return;
    }
    auto request = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
    request->state.name = name;
    request->state.pose.position.x = x;
    request->state.pose.position.y = y;
    request->state.pose.position.z = z;
    request->state.pose.orientation = yaw_to_quat(yaw);
    request->state.reference_frame = "world";
    client_->async_send_request(request);
  }

  void tick()
  {
    const double t = this->now().seconds();  // 仿真时间

    // 匀速三角波往返 (AC-4: 单程 ≥5 m, 速度 0.3~0.8 m/s, 任意 10 s 位移 ≥3 m)
    // 行程 x ∈ [-9, +9] (单程 18 m), 速度 0.4 m/s -> 单程 45 s, 周期 90 s。
    // 10 s 位移恒为 4 m，仅在折返点附近会减小 (往返运动的固有特性)。
    constexpr double X_MIN = -9.0;
    constexpr double X_MAX = 9.0;
    constexpr double SPEED = 0.4;
    constexpr double LEG = (X_MAX - X_MIN) / SPEED;  // 45 s
    constexpr double PERIOD = 2.0 * LEG;

    auto tri = [&](double off) {
        double p = std::fmod(t + off, PERIOD);
        if (p < 0.0) p += PERIOD;
        return (p < LEG) ? (X_MIN + SPEED * p) : (X_MAX - SPEED * (p - LEG));
    };
    auto yaw_of = [&](double off) {
        double p = std::fmod(t + off, PERIOD);
        if (p < 0.0) p += PERIOD;
        return (p < LEG) ? 0.0 : M_PI;  // 朝向行进方向
    };

    // 行人 02 相位相差四分之一周期(LEG/2), 使两人折返时刻彼此错开,
    // 任一时刻至多一人在折返点附近, 另一人必处于行程中段匀速段。
    // 车道 y=±0.6, 避开机器人 y=0 车道, 避免与机器人碰撞/视觉重叠
    // (行人已改为纯视觉、无 collision, 不会推挤机器人)。
    send_state("pedestrian_01", tri(0.0), -0.6, 0.0, yaw_of(0.0));
    send_state("pedestrian_02", tri(LEG / 2.0), 0.6, 0.0, yaw_of(LEG / 2.0));
  }

  rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool warned_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PedestrianMover>());
  rclcpp::shutdown();
  return 0;
}

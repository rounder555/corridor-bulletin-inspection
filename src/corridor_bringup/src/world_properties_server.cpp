// world_properties_server: 提供 /gazebo/get_world_properties 服务 (AC-2)
// 背景: ROS2 Humble 的 gazebo_ros 未提供该服务(仅 ROS1 有), 导致 AC-2 的
//       验证命令 `ros2 service call /gazebo/get_world_properties` 无法执行。
// 做法: 订阅 gazebo_ros_state 插件发布的 /gazebo/model_states, 缓存模型名与位姿;
//       以标准类型 gazebo_msgs/srv/GetWorldProperties 对外提供同名服务, 返回
//       模型名清单与仿真时间(srv 无位姿字段, 调用时把名称+位姿逐条打印到日志,
//       位姿亦可配合标准的 /gazebo/get_entity_state 获取)。
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <gazebo_msgs/msg/model_states.hpp>
#include <gazebo_msgs/srv/get_world_properties.hpp>

class WorldPropertiesServer : public rclcpp::Node
{
public:
  WorldPropertiesServer() : Node("world_properties_server")
  {
    sub_ = create_subscription<gazebo_msgs::msg::ModelStates>(
      "/gazebo/model_states", rclcpp::QoS(10),
      [this](gazebo_msgs::msg::ModelStates::SharedPtr msg) {
        names_ = msg->name;
        poses_ = msg->pose;
        have_data_ = true;
      });

    srv_ = create_service<gazebo_msgs::srv::GetWorldProperties>(
      "/gazebo/get_world_properties",
      [this](
        const std::shared_ptr<gazebo_msgs::srv::GetWorldProperties::Request> request,
        std::shared_ptr<gazebo_msgs::srv::GetWorldProperties::Response> response) {
        (void)request;
        response->model_names = names_;
        response->sim_time = this->now().seconds();
        response->rendering_enabled = false;  // headless 场景; GUI 与否不影响本验证
        response->success = have_data_;
        response->status_message =
          have_data_ ? "OK" : "no /gazebo/model_states received yet";

        RCLCPP_INFO(get_logger(), "get_world_properties -> %zu models (sim_time=%.3f)",
          names_.size(), response->sim_time);
        for (size_t i = 0; i < names_.size(); ++i) {
          const auto & p = poses_[i].position;
          RCLCPP_INFO(get_logger(), "  [%2zu] %-18s pos=(%7.3f,%7.3f,%7.3f)",
            i, names_[i].c_str(), p.x, p.y, p.z);
        }
      });

    RCLCPP_INFO(get_logger(),
      "world_properties_server started (serving /gazebo/get_world_properties)");
  }

private:
  rclcpp::Subscription<gazebo_msgs::msg::ModelStates>::SharedPtr sub_;
  rclcpp::Service<gazebo_msgs::srv::GetWorldProperties>::SharedPtr srv_;
  std::vector<std::string> names_;
  std::vector<geometry_msgs::msg::Pose> poses_;
  bool have_data_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WorldPropertiesServer>());
  rclcpp::shutdown();
  return 0;
}

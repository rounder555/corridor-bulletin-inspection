// 相机 frame_id 改写节点 (AC-6)
// gazebo_ros_camera 插件把 color / depth / points 全部标成同一个 frame
// (camera_link)，不符合 INTERFACES 冻结表：
//   彩色图像 -> camera_color_optical_frame
//   深度图像 / 点云 -> camera_depth_optical_frame
// 本节点订阅插件的内部话题 /camera/raw/*，改写 header.frame_id 后重发到
// 规范话题 /camera/color/* 与 /camera/depth/*。QoS 沿用 SensorDataQoS。
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class CameraFrameRepublisher : public rclcpp::Node
{
public:
  CameraFrameRepublisher() : Node("camera_frame_republisher")
  {
    const auto qos = rclcpp::SensorDataQoS();

    // ---- 彩色 (frame -> camera_color_optical_frame) ----
    pub_color_img_ = create_publisher<sensor_msgs::msg::Image>(
      "/camera/color/image_raw", qos);
    sub_color_img_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/raw/color/image_raw", qos,
      [this](sensor_msgs::msg::Image::SharedPtr msg) {
        msg->header.frame_id = "camera_color_optical_frame";
        pub_color_img_->publish(*msg);
      });

    pub_color_info_ = create_publisher<sensor_msgs::msg::CameraInfo>(
      "/camera/color/camera_info", qos);
    sub_color_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/raw/color/camera_info", qos,
      [this](sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        msg->header.frame_id = "camera_color_optical_frame";
        pub_color_info_->publish(*msg);
      });

    // ---- 深度相机内参 (frame -> camera_depth_optical_frame) ----
    // 注: /camera/depth/image_raw 与 /camera/depth/points 由 depth_points_publisher
    //     统一处理 (深度图重发 + 降采样点云), 避免多订阅者争抢导致深度图掉帧。
    pub_depth_info_ = create_publisher<sensor_msgs::msg::CameraInfo>(
      "/camera/depth/camera_info", qos);
    sub_depth_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/raw/depth/camera_info", qos,
      [this](sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        msg->header.frame_id = "camera_depth_optical_frame";
        pub_depth_info_->publish(*msg);
      });

    RCLCPP_INFO(get_logger(), "camera_frame_republisher started");
  }

private:
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_color_img_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_color_img_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_color_info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_color_info_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_depth_info_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_depth_info_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraFrameRepublisher>());
  rclcpp::shutdown();
  return 0;
}

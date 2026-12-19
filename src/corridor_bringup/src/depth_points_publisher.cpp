// depth_points_publisher: 负责深度分支 (AC-5 / AC-6)
// 1) 深度图重发: 订阅插件内部 /camera/raw/depth/image_raw, 改写 frame_id 为
//    camera_depth_optical_frame 后重发到 /camera/depth/image_raw。
// 2) 点云生成: 从同一深度图降采样 (STEP 像素步长), 以 K 反投影, 发布到
//    /camera/depth/points, frame=camera_depth_optical_frame。
// 背景: gazebo_ros_camera 插件产出的全分辨率点云 (640x480, ~4.9 MB/帧)
//       在本软件渲染环境仅约 1.5 Hz, 达不到 5 Hz 下限, 故降采样生成。
//       深度图与点云合并在同一节点, 避免多个订阅者争抢导致深度图掉帧。
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

class DepthPointsPublisher : public rclcpp::Node
{
public:
  DepthPointsPublisher() : Node("depth_points_publisher")
  {
    const auto qos = rclcpp::SensorDataQoS();
    pub_depth_img_ = create_publisher<sensor_msgs::msg::Image>(
      "/camera/depth/image_raw", qos);
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/camera/depth/points", qos);
    sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/raw/depth/camera_info", qos,
      [this](sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        k_ = msg->k; has_k_ = true;
      });
    sub_depth_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/raw/depth/image_raw", qos,
      std::bind(&DepthPointsPublisher::on_depth, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "depth_points_publisher started (STEP=%d)", STEP);
  }

private:
  static constexpr int STEP = 3;          // 像素降采样步长
  static constexpr double MAX_DEPTH = 10.0;

  void on_depth(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    // 深度图重发 (frame_id 规范化)
    msg->header.frame_id = "camera_depth_optical_frame";
    pub_depth_img_->publish(*msg);

    if (!has_k_) { return; }
    if (msg->encoding != "32FC1") { return; }  // 只处理 32FC1 (米)

    const int w = static_cast<int>(msg->width);
    const int h = static_cast<int>(msg->height);
    const int ow = (w + STEP - 1) / STEP;
    const int oh = (h + STEP - 1) / STEP;

    const double fx = k_[0], cx = k_[2], fy = k_[4], cy = k_[5];

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = msg->header.stamp;
    cloud.header.frame_id = "camera_depth_optical_frame";
    cloud.height = static_cast<uint32_t>(oh);
    cloud.width = static_cast<uint32_t>(ow);
    cloud.is_bigendian = false;
    cloud.is_dense = false;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2Fields(3,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32);
    mod.resize(static_cast<size_t>(ow) * oh);

    sensor_msgs::PointCloud2Iterator<float> itx(cloud, "x");
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const size_t row_bytes = msg->step;
    for (int ov = 0; ov < oh; ++ov) {
      const int v = ov * STEP;
      const uint8_t * row = msg->data.data() + static_cast<size_t>(v) * row_bytes;
      for (int ou = 0; ou < ow; ++ou, ++itx) {
        const int u = ou * STEP;
        float d;
        std::memcpy(&d, row + static_cast<size_t>(u) * sizeof(float), sizeof(float));
        float * px = &(*itx);
        if (!std::isfinite(d) || d <= 0.0f || d > MAX_DEPTH) {
          px[0] = nan; px[1] = nan; px[2] = nan;
        } else {
          px[0] = static_cast<float>((static_cast<double>(u) - cx) * d / fx);
          px[1] = static_cast<float>((static_cast<double>(v) - cy) * d / fy);
          px[2] = d;
        }
      }
    }
    pub_->publish(cloud);
  }

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_depth_img_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_;
  std::array<double, 9> k_{};
  bool has_k_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthPointsPublisher>());
  rclcpp::shutdown();
  return 0;
}

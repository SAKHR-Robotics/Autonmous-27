#include <memory>
#include <limits>
#include <functional>
#include <vector>
#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "vision_msgs/msg/detection3_d_array.hpp"

class CostmapBridgeNode : public rclcpp::Node
{
public:
  CostmapBridgeNode()
  : Node("costmap_bridge_node")
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    const auto input = declare_parameter("input_topic", "/perception/obstacles_only", fixed);
    const auto output = declare_parameter("output_topic", "/bridge/pointcloud", fixed);
    spacing_ = declare_parameter("sample_spacing", 0.05, fixed);
    const auto cap = declare_parameter<int64_t>("max_points", 200000, fixed);
    // PointCloud2's uint32 row_step must hold all padded XYZ samples.
    if (!std::isfinite(spacing_) || spacing_ <= 0.0 || cap < 1 ||
      cap > std::numeric_limits<uint32_t>::max() / 16)
    {
      throw std::invalid_argument("Invalid sample_spacing or max_points");
    }
    max_points_ = static_cast<std::size_t>(cap);
    obstacle_subscriber_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      input, 10, std::bind(&CostmapBridgeNode::obstacle_callback, this, std::placeholders::_1));
    pointcloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output, 10);
    RCLCPP_INFO(
      get_logger(), "Sampling %s at %.4g m into %s (cap %zu)",
      input.c_str(), spacing_, output.c_str(), max_points_);
  }

private:
  double spacing_;
  std::size_t max_points_;

  struct Point3D
  {
    float x;
    float y;
    float z;
  };

  void obstacle_callback(
    const vision_msgs::msg::Detection3DArray::SharedPtr msg)
  {
    std::vector<Point3D> sampled_points;
    // Use an integer grid so sub-cell boxes and non-integral spans include
    // both edges. Bound the conversion even for extremely small spacing.
    const auto intervals = [this](double half) {
        return static_cast<std::size_t>(std::clamp(
          std::ceil(2.0 * half / spacing_), 1.0, static_cast<double>(max_points_)));
      };
    constexpr double float_limit = std::numeric_limits<float>::max();
    for (const auto & detection : msg->detections)
    {
      const auto & center = detection.bbox.center.position;
      const auto & size = detection.bbox.size;
      const auto & orient = detection.bbox.center.orientation;

      if (sampled_points.size() >= max_points_) {
        break;
      }
      // The cloud has one frame and FLOAT32 xyz fields.
      if (!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
          !std::isfinite(size.x) || !std::isfinite(size.y) || !std::isfinite(size.z) ||
          !std::isfinite(orient.x) || !std::isfinite(orient.y) || !std::isfinite(orient.z) || !std::isfinite(orient.w) ||
          size.x <= 0.0 || size.y <= 0.0 || size.z <= 0.0 || size.x > 100.0 || size.y > 100.0 ||
          size.z > 100.0 || std::abs(center.x) > float_limit ||
          std::abs(center.y) > float_limit || std::abs(center.z) > float_limit ||
          (!detection.header.frame_id.empty() && detection.header.frame_id != msg->header.frame_id))
      {
        continue;
      }

      // Compute yaw from quaternion: atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
      const double norm2 = orient.x*orient.x + orient.y*orient.y + orient.z*orient.z + orient.w*orient.w;
      if (!std::isfinite(norm2) || norm2 < 1e-12) { continue; }
      double siny_cosp = 2.0 * (orient.w * orient.z + orient.x * orient.y) / norm2;
      double cosy_cosp = 1.0 - 2.0 * (orient.y * orient.y + orient.z * orient.z) / norm2;
      double yaw = std::atan2(siny_cosp, cosy_cosp);

      double half_x = size.x / 2.0;
      double half_y = size.y / 2.0;
      if ((std::abs(orient.x) + std::abs(orient.y)) / std::sqrt(norm2) > 1e-3) {
        // Memory may express a tilted box in odom. Include vertical extent
        // in its conservative XY projection instead of silently dropping tilt.
        const double hx = size.x / 2.0, hy = size.y / 2.0, hz = size.z / 2.0;
        half_x = (
          std::abs(1 - 2*(orient.y*orient.y + orient.z*orient.z)/norm2)*hx +
          std::abs(2*(orient.x*orient.y - orient.z*orient.w)/norm2)*hy +
          std::abs(2*(orient.x*orient.z + orient.y*orient.w)/norm2)*hz);
        half_y = (
          std::abs(2*(orient.x*orient.y + orient.z*orient.w)/norm2)*hx +
          std::abs(1 - 2*(orient.x*orient.x + orient.z*orient.z)/norm2)*hy +
          std::abs(2*(orient.y*orient.z - orient.x*orient.w)/norm2)*hz);
        yaw = 0.0;
      }

      const auto nx = intervals(half_x);
      const auto ny = intervals(half_y);
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      for (std::size_t i = 0; i <= nx && sampled_points.size() < max_points_; ++i) {
        const double dx = half_x * (2.0 * i / nx - 1.0);
        for (std::size_t j = 0; j <= ny && sampled_points.size() < max_points_; ++j) {
          const double dy = half_y * (2.0 * j / ny - 1.0);
          sampled_points.push_back({
              static_cast<float>(center.x + dx * c - dy * s),
              static_cast<float>(center.y + dx * s + dy * c),
              static_cast<float>(center.z)});
        }
      }
    }

    if (sampled_points.size() == max_points_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Point cap reached. Obstacle coverage may be partial.");
    }

    // Prepare PointCloud2 message
    sensor_msgs::msg::PointCloud2 pointcloud;
    pointcloud.header = msg->header;
    pointcloud.height = 1;
    pointcloud.width = static_cast<uint32_t>(sampled_points.size());
    pointcloud.is_dense = true;

    // Set XYZ fields and buffer size
    sensor_msgs::PointCloud2Modifier modifier(pointcloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(sampled_points.size());

    if (sampled_points.empty()) {
      pointcloud_publisher_->publish(pointcloud);
      return;
    }

    // Fill point cloud data
    sensor_msgs::PointCloud2Iterator<float> iter_x(pointcloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(pointcloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(pointcloud, "z");

    for (const auto & pt : sampled_points)
    {
      *iter_x = pt.x;
      *iter_y = pt.y;
      *iter_z = pt.z;
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }

    pointcloud_publisher_->publish(pointcloud);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      5000,
      "Published PointCloud2 with %zu points covering %zu obstacles.",
      sampled_points.size(),
      msg->detections.size());
  }

  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr
    obstacle_subscriber_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    pointcloud_publisher_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CostmapBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

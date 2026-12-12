#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

// All subscriptions and the wall timer use the same mutually exclusive callback
// group. Never replay a cached velocity when observations become current again.
class NavigationGuard : public rclcpp::Node
{
  using Twist = geometry_msgs::msg::Twist;
  using Odometry = nav_msgs::msg::Odometry;
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Steady = std::chrono::steady_clock;
  using Stamp = builtin_interfaces::msg::Time;

  struct Observation
  {
    Stamp stamp{};
    Steady::time_point received{};
  };

public:
  NavigationGuard()
  : Node("navigation_guard"), buffer_(get_clock()), listener_(buffer_, this, false)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    max_age_ = declare_parameter("max_input_age_s", 1.0, fixed);
    if (!std::isfinite(max_age_) || max_age_ <= 0.0) {
      throw std::invalid_argument("max_input_age_s must be finite and positive");
    }
    output_ = create_publisher<Twist>("cmd_vel", 1);
    odometry_ = create_subscription<Odometry>(
      declare_parameter("odom_topic", "/odometry/filtered", fixed), rclcpp::SensorDataQoS().keep_last(1),
      [this](const Odometry & msg) {
        observe(odom_, msg.header.stamp, msg.header.frame_id == "odom" &&
          msg.child_frame_id == "base_link");
      });
    obstacles_ = create_subscription<Cloud>(
      declare_parameter("cloud_topic", "/bridge/pointcloud", fixed), rclcpp::SensorDataQoS().keep_last(1),
      [this](const Cloud & msg) {
        observe(cloud_, msg.header.stamp, !msg.header.frame_id.empty());
      });
    input_ = create_subscription<Twist>(
      "cmd_vel_smoothed", 1, [this](const Twist & command) {
        last_command_ = Steady::now();
        const bool valid = std::isfinite(command.linear.x) && std::isfinite(command.angular.z) &&
          command.linear.y == 0 && command.linear.z == 0 &&
          command.angular.x == 0 && command.angular.y == 0;
        output_->publish(valid && ready() ? command : Twist{});
      });
    // Also stop on silence, including paused /clock and a stopped smoother.
    watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {
        if (!ready() || Steady::now() - last_command_ >= std::chrono::seconds(1)) {
          output_->publish(Twist{});
        }
      });
  }

private:
  int64_t clock_sample()
  {
    const auto stamp = now().nanoseconds();
    if (stamp < previous_time_) {
      odom_ = {};
      cloud_ = {};
    }
    previous_time_ = stamp;
    return stamp;
  }

  bool fresh(const Stamp & stamp, int64_t current) const
  {
    const int64_t ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    return stamp.nanosec < 1000000000U && ns > 0 && ns <= current &&
           (current - ns) * 1e-9 < max_age_;
  }

  void observe(Observation & last, const Stamp & stamp, bool valid_frame)
  {
    const auto current = clock_sample();
    if (!valid_frame || !fresh(stamp, current)) {
      last = {};
    } else if (stamp.sec > last.stamp.sec ||
      (stamp.sec == last.stamp.sec && stamp.nanosec > last.stamp.nanosec))
    {
      last = {stamp, Steady::now()};
    }
  }

  bool ready()
  {
    const auto current = clock_sample();
    const auto wall = Steady::now();
    const auto limit = std::chrono::duration<double>(max_age_);
    bool available = fresh(odom_.stamp, current) && fresh(cloud_.stamp, current) &&
      wall - odom_.received < limit && wall - cloud_.received < limit;
    if (available) {
      try {
        // Latest common time also works with a static map -> odom transform.
        const auto tf = buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
        available = fresh(tf.header.stamp, current);
      } catch (const tf2::TransformException &) {
        available = false;
      }
    }
    if (available != ready_) {
      ready_ = available;
      if (ready_) {
        RCLCPP_INFO(get_logger(), "Inputs current. Waiting for new smoothed commands.");
      } else {
        RCLCPP_WARN(get_logger(), "Holding zero velocity. Check odometry, obstacle cloud and TF.");
      }
    }
    return available;
  }

  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  double max_age_;
  int64_t previous_time_{0};
  bool ready_{false};
  Observation odom_, cloud_;
  Steady::time_point last_command_{};
  rclcpp::Publisher<Twist>::SharedPtr output_;
  rclcpp::Subscription<Twist>::SharedPtr input_;
  rclcpp::Subscription<Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<Cloud>::SharedPtr obstacles_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavigationGuard>());
  rclcpp::shutdown();
  return 0;
}

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace erc_path_planner
{
// Keep the installed Smac implementation, parameters and lifecycle. Validate its
// final (possibly smoothed) result before planner_server can return it to Nav2.
class BoundedSmacPlanner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    costmap_ = costmap;
    smac_ = loader_.createSharedInstance("nav2_smac_planner::SmacPlannerHybrid");
    smac_->configure(parent, name, tf, costmap);
  }

  void activate() override {smac_->activate();}
  void deactivate() override {smac_->deactivate();}
  void cleanup() override
  {
    smac_->cleanup();
    smac_.reset();
    costmap_.reset();
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    auto path = smac_->createPlan(start, goal, cancel_checker);
    const auto footprint = costmap_->getRobotFootprint();
    if (path.poses.empty() || footprint.size() < 3) {
      throw nav2_core::NoValidPathCouldBeFound("Missing path or footprint");
    }
    auto * grid = costmap_->getCostmap();
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const double left = grid->getOriginX();
    const double bottom = grid->getOriginY();
    const double right = left + grid->getSizeInCellsX() * grid->getResolution();
    const double top = bottom + grid->getSizeInCellsY() * grid->getResolution();

    // The center interpolates linearly. A rotating vertex deviates from its
    // chord by at most radius * delta_yaw^2 / 8 (linear interpolation error).
    // Both endpoints must have that much clearance on all four sides.
    double radius = 0.0;
    for (const auto & vertex : footprint) {
      radius = std::max(radius, std::hypot(vertex.x, vertex.y));
    }
    double last_yaw = tf2::getYaw(start.pose.orientation);
    double last_clearance = clearance(start.pose, last_yaw, footprint, left, bottom, right, top);
    for (const auto & stamped : path.poses) {
      const double yaw = tf2::getYaw(stamped.pose.orientation);
      const double delta = std::remainder(yaw - last_yaw, 2.0 * M_PI);
      const double margin = radius * delta * delta / 8.0;
      const double current = clearance(stamped.pose, yaw, footprint, left, bottom, right, top);
      if (!(last_clearance > margin && current > margin)) {
        throw nav2_core::NoValidPathCouldBeFound("Swept rover footprint crosses map boundary");
      }
      last_yaw = yaw;
      last_clearance = current;
    }
    return path;
  }

private:
  static double clearance(
    const geometry_msgs::msg::Pose & pose, double yaw,
    const nav2_costmap_2d::Footprint & footprint,
    double left, double bottom, double right, double top)
  {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    double distance = right - left;
    for (const auto & vertex : footprint) {
      const double x = pose.position.x + vertex.x * c - vertex.y * s;
      const double y = pose.position.y + vertex.x * s + vertex.y * c;
      if (!std::isfinite(x) || !std::isfinite(y)) {
        return -1.0;
      }
      distance = std::min({distance, x - left, right - x, y - bottom, top - y});
    }
    return distance;
  }

  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader_{"nav2_core", "nav2_core::GlobalPlanner"};
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  nav2_core::GlobalPlanner::Ptr smac_;
};
}  // namespace erc_path_planner

PLUGINLIB_EXPORT_CLASS(erc_path_planner::BoundedSmacPlanner, nav2_core::GlobalPlanner)

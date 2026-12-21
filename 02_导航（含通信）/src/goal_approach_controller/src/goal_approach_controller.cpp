#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace goal_approach_controller
{
namespace
{
double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(norm) || norm < 1e-9) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny, cosy);
}

double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}
}  // namespace

class GoalApproachController : public nav2_core::Controller
{
public:
  GoalApproachController() = default;
  ~GoalApproachController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("GoalApproachController parent node expired");
    }
    name_ = name;
    logger_ = node->get_logger();
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".inner_plugin",
      rclcpp::ParameterValue(
        "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_distance", rclcpp::ParameterValue(0.8));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".approach_velocity", rclcpp::ParameterValue(0.06));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".direct_approach_distance", rclcpp::ParameterValue(0.3));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".direct_approach_kp", rclcpp::ParameterValue(0.8));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".direct_approach_angular_kp", rclcpp::ParameterValue(0.8));
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".max_approach_angular_velocity", rclcpp::ParameterValue(0.25));

    std::string inner_plugin_type;
    node->get_parameter(name + ".inner_plugin", inner_plugin_type);
    node->get_parameter(name + ".approach_distance", approach_distance_);
    node->get_parameter(name + ".approach_velocity", approach_velocity_);
    node->get_parameter(name + ".direct_approach_distance", direct_approach_distance_);
    node->get_parameter(name + ".direct_approach_kp", direct_approach_kp_);
    node->get_parameter(name + ".direct_approach_angular_kp", direct_approach_angular_kp_);
    node->get_parameter(name + ".max_approach_angular_velocity", max_approach_angular_velocity_);
    if (!std::isfinite(approach_distance_) || approach_distance_ < 0.0 ||
      !std::isfinite(approach_velocity_) || approach_velocity_ <= 0.0 ||
      !std::isfinite(direct_approach_distance_) || direct_approach_distance_ < 0.0 ||
      !std::isfinite(direct_approach_kp_) || direct_approach_kp_ < 0.0 ||
      !std::isfinite(direct_approach_angular_kp_) || direct_approach_angular_kp_ < 0.0 ||
      !std::isfinite(max_approach_angular_velocity_) || max_approach_angular_velocity_ < 0.0)
    {
      throw std::invalid_argument("GoalApproachController parameters must be finite and non-negative");
    }
    if (direct_approach_distance_ > approach_distance_) {
      throw std::invalid_argument("direct_approach_distance must not exceed approach_distance");
    }
    // The pluginlib deleter holds a reference to the ClassLoader, so destroy
    // the inner controller before replacing or destroying the loader.
    inner_controller_.reset();
    loader_.reset();
    loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core", "nav2_core::Controller");
    inner_controller_ = loader_->createUniqueInstance(inner_plugin_type);
    inner_controller_->configure(parent, name, tf, costmap_ros);
    RCLCPP_INFO(
      logger_,
      "GoalApproachController wrapping [%s]: approach_distance=%.2f m, "
      "approach_velocity=%.2f m/s, direct_approach_distance=%.2f m, "
      "direct_approach_kp=%.2f, direct_approach_angular_kp=%.2f",
      inner_plugin_type.c_str(), approach_distance_, approach_velocity_,
      direct_approach_distance_, direct_approach_kp_, direct_approach_angular_kp_);
  }

  void cleanup() override {inner_controller_->cleanup();}
  void activate() override {inner_controller_->activate();}
  void deactivate() override {inner_controller_->deactivate();}

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    has_goal_ = !path.poses.empty();
    if (has_goal_) {
      goal_ = path.poses.back();
    }
    inner_controller_->setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    auto cmd = inner_controller_->computeVelocityCommands(pose, velocity, goal_checker);
    if (!has_goal_) {
      return cmd;
    }
    const double dx = goal_.pose.position.x - pose.pose.position.x;
    const double dy = goal_.pose.position.y - pose.pose.position.y;
    const double dist = std::hypot(dx, dy);
    if (!std::isfinite(dist)) {
      return cmd;
    }
    if (dist < direct_approach_distance_) {
      // The chassis accepts planar x/z commands but is driven as a differential
      // base in this navigation stack, so align toward the goal and approach
      // forward instead of commanding lateral velocity.
      const double yaw = yawFromQuaternion(pose.pose.orientation);
      const double goal_yaw = yawFromQuaternion(goal_.pose.orientation);
      const double target_speed = std::min(approach_velocity_, dist * direct_approach_kp_);
      cmd.twist.linear.y = 0.0;
      if (!std::isfinite(yaw)) {
        cmd.twist.linear.x = 0.0;
        cmd.twist.angular.z = 0.0;
      } else if (dist > 0.05) {
        const double bearing_error = wrapAngle(std::atan2(dy, dx) - yaw);
        if (std::abs(bearing_error) > 0.35) {
          cmd.twist.linear.x = 0.0;
        } else {
          cmd.twist.linear.x = target_speed * std::max(0.0, std::cos(bearing_error));
        }
        cmd.twist.angular.z = std::clamp(
          bearing_error * direct_approach_angular_kp_,
          -max_approach_angular_velocity_, max_approach_angular_velocity_);
      } else {
        cmd.twist.linear.x = 0.0;
        if (std::isfinite(goal_yaw)) {
          const double error = wrapAngle(goal_yaw - yaw);
          cmd.twist.angular.z = std::clamp(
            error * direct_approach_angular_kp_,
            -max_approach_angular_velocity_, max_approach_angular_velocity_);
        } else {
          cmd.twist.angular.z = 0.0;
        }
      }
    } else if (dist < approach_distance_) {
      const double speed = std::hypot(cmd.twist.linear.x, cmd.twist.linear.y);
      if (speed > approach_velocity_) {
        const double scale = approach_velocity_ / speed;
        cmd.twist.linear.x *= scale;
        cmd.twist.linear.y *= scale;
        cmd.twist.angular.z *= scale;
      }
    }
    return cmd;
  }

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override
  {
    inner_controller_->setSpeedLimit(speed_limit, percentage);
  }

private:
  // Declared first so reverse destruction order destroys the plugin instance
  // while its class loader is still alive.
  std::unique_ptr<pluginlib::ClassLoader<nav2_core::Controller>> loader_;
  pluginlib::UniquePtr<nav2_core::Controller> inner_controller_;
  rclcpp::Logger logger_{rclcpp::get_logger("goal_approach_controller")};
  std::string name_;
  geometry_msgs::msg::PoseStamped goal_;
  bool has_goal_{false};
  double approach_distance_{0.8};
  double approach_velocity_{0.06};
  double direct_approach_distance_{0.3};
  double direct_approach_kp_{0.8};
  double direct_approach_angular_kp_{0.8};
  double max_approach_angular_velocity_{0.25};
};

}  // namespace goal_approach_controller

PLUGINLIB_EXPORT_CLASS(
  goal_approach_controller::GoalApproachController,
  nav2_core::Controller)

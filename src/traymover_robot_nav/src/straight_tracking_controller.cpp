#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <string>
#include <utility>

#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "straight_tracking.hpp"

namespace traymover_robot_nav
{
using nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;
using SteadyClock = std::chrono::steady_clock;

class StraightTrackingController : public RegulatedPurePursuitController
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    RegulatedPurePursuitController::configure(parent, name, std::move(tf), std::move(costmap_ros));
    const auto node = parent.lock();
    const auto parameter = [&](const std::string & key, auto fallback) {
        const auto qualified = name + "." + key;
        if (!node->has_parameter(qualified)) {
          node->declare_parameter(qualified, fallback);
        }
        return node->get_parameter(qualified).get_value<decltype(fallback)>();
      };
    route_state_topic_ = parameter("straight_route_state_topic", std::string());
    heading_frame_ = parameter("straight_heading_frame", std::string("odom"));
    wheel_track_ = parameter("straight_wheel_track", 0.455);
    wheel_trim_ = parameter("right_wheel_trim", 0.0);
    if (!std::isfinite(wheel_track_) || wheel_track_ <= 0.0 ||
      !std::isfinite(wheel_trim_) || std::abs(wheel_trim_) > kMaxTrim)
    {
      throw nav2_core::PlannerException("Invalid straight tracking wheel trim or track width");
    }

    if (!route_state_topic_.empty()) {
      route_state_sub_ = node->create_subscription<std_msgs::msg::String>(
        route_state_topic_, rclcpp::QoS(1),
        [this](std_msgs::msg::String::ConstSharedPtr state) {
          std::lock_guard<std::mutex> lock(mutex_);
          route_tracking_ = state->data == "FOLLOWING_ROUTE";
          route_updated_ = SteadyClock::now();
        });
    }
  }

  void deactivate() override
  {
    RegulatedPurePursuitController::deactivate();
    std::lock_guard<std::mutex> lock(mutex_);
    route_tracking_ = false;
    heading_.reset();
    last_cycle_ = {};
    last_command_ = {};
  }

  void cleanup() override
  {
    route_state_sub_.reset();
    RegulatedPurePursuitController::cleanup();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * goal_checker) override
  {
    const auto now = SteadyClock::now();
    double dt;
    bool on_route;
    double turn_speed_limit = std::numeric_limits<double>::infinity();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double gap = std::chrono::duration<double>(now - last_cycle_).count();
      last_cycle_ = now;
      dt = std::min(gap, 2.0 * control_duration_);
      if (gap > 0.45) {
        heading_.reset();
        last_command_ = {
          std::max(0.0, speed.linear.x), std::isfinite(speed.angular.z) ? speed.angular.z : 0.0};
        dt = control_duration_;
      }

      // Match the Option 22 gate's planner-state lifetime so a delayed
      // tracking heartbeat does not change the steering mode within it.
      on_route = route_state_topic_.empty() ||
        (route_tracking_ && now - route_updated_ <= std::chrono::seconds(2));
      const bool heading_was_active = heading_.active();
      if (on_route && !allow_reversing_ &&
        updateStraightHeading(pose, speed, dt, turn_speed_limit))
      {
        if (!heading_was_active) {
          RCLCPP_INFO_THROTTLE(logger_, *clock_, 2000, "Straight heading control active in odom");
        }
        return computeStraightCommand(pose, speed, dt, turn_speed_limit);
      }

      heading_.reset();
    }

    auto command = RegulatedPurePursuitController::computeVelocityCommands(pose, speed, goal_checker);
    std::lock_guard<std::mutex> lock(mutex_);
    auto & twist = command.twist;
    // Detours and goal/entry rotations use the existing pursuit outputs.
    if (on_route && (route_state_topic_.empty() || route_tracking_) && twist.linear.x > 0.0) {
      const auto moving = smoothForwardCommand(
        {twist.linear.x, twist.angular.z}, last_command_, turn_speed_limit,
        std::min(max_angular_accel_, 0.60), dt);
      if (moving.linear != twist.linear.x || moving.angular != twist.angular.z) {
        std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*costmap_->getMutex());
        if (!use_collision_detection_ ||
          !isCollisionImminent(pose, moving.linear, moving.angular, getLookAheadDistance(speed)))
        {
          twist.linear.x = moving.linear;
          twist.angular.z = moving.angular;
        }
      }
    }
    last_command_ = {twist.linear.x, twist.angular.z};
    return command;
  }

private:
  bool updateStraightHeading(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    double dt, double & turn_speed_limit)
  {
    if (global_plan_.poses.empty() ||
      !std::isfinite(speed.linear.x) || !std::isfinite(speed.angular.z))
    {
      return false;
    }

    geometry_msgs::msg::PoseStamped map_pose, odom_pose;
    if (!transformPose(global_plan_.header.frame_id, pose, map_pose) ||
      !transformPose(heading_frame_, pose, odom_pose))
    {
      return false;
    }

    // Find the same forward section that RPP will use when it prunes the plan.
    using namespace nav2_util::geometry_utils;
    const auto end = global_plan_.poses.cend();
    const auto begin = global_plan_.poses.cbegin();
    const auto search_end = first_after_integrated_distance(begin, end, max_robot_pose_search_dist_);
    const auto closest = min_by(begin, search_end, [&](const auto & point) {
        return euclidean_distance(map_pose, point);
      });
    turn_speed_limit = upcomingTurnSpeedLimit(closest, end);
    StraightSection section;
    if (!straightSection(closest, end, map_pose.pose.position, section)) {
      return false;
    }
    return heading_.update(
      section, tf2::getYaw(map_pose.pose.orientation), tf2::getYaw(odom_pose.pose.orientation),
      speed.angular.z, dt);
  }

  geometry_msgs::msg::TwistStamped computeStraightCommand(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    double dt, double turn_speed_limit)
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*costmap_->getMutex());
    const auto path = transformGlobalPlan(pose);
    const auto carrot = getLookAheadPoint(getLookAheadDistance(speed), path);
    carrot_pub_->publish(createCarrotMsg(carrot));

    geometry_msgs::msg::TwistStamped command;
    command.header = pose.header;
    auto & twist = command.twist;
    twist.linear.x = desired_linear_vel_;
    double direction = 1.0;
    applyConstraints(
      0.0, speed, costAtPose(pose.pose.position.x, pose.pose.position.y),
      path, twist.linear.x, direction);
    // Keep rolling during heading alignment, with less speed for a larger error.
    twist.linear.x *= 1.0 - std::min(0.45, 1.5 * std::abs(deadband(heading_.error(), 0.08)));

    const double angular = bounded(
      heading_.steering(wheelTrimAngular(twist.linear.x, wheel_trim_, wheel_track_)), 0.12);
    const auto moving = smoothForwardCommand(
      {twist.linear.x, angular}, last_command_, turn_speed_limit,
      std::min(max_angular_accel_, 0.35), dt);
    twist.linear.x = moving.linear;
    twist.angular.z = moving.angular;
    const auto & target = carrot.pose.position;
    if (use_collision_detection_ &&
      isCollisionImminent(pose, twist.linear.x, twist.angular.z, std::hypot(target.x, target.y)))
    {
      throw nav2_core::PlannerException("Straight heading controller detected collision ahead");
    }
    last_command_ = moving;
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 2000, "Straight tracking: map yaw error %+.3f rad, "
      "tracking yaw error %+.3f rad, command %+.3f rad/s, odom %+.3f rad/s",
      heading_.mapError(), heading_.error(), twist.angular.z, speed.angular.z);
    return command;
  }

  static constexpr double kMaxTrim = 0.04;
  std::string route_state_topic_, heading_frame_;
  StraightHeading heading_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr route_state_sub_;
  SteadyClock::time_point route_updated_{}, last_cycle_{};
  bool route_tracking_{false};
  ForwardCommand last_command_{};
  double wheel_trim_{0.0}, wheel_track_{0.455};
};

constexpr double StraightTrackingController::kMaxTrim;
}  // namespace traymover_robot_nav

PLUGINLIB_EXPORT_CLASS(traymover_robot_nav::StraightTrackingController, nav2_core::Controller)

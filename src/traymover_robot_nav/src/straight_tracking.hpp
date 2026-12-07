#ifndef TRAYMOVER_ROBOT_NAV__STRAIGHT_TRACKING_HPP_
#define TRAYMOVER_ROBOT_NAV__STRAIGHT_TRACKING_HPP_

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

#include "nav_msgs/msg/path.hpp"

namespace traymover_robot_nav
{
struct StraightSection
{
  double yaw;
  double cross_track;
};

// Detect the route geometry independently of the robot's reported heading.
inline bool straightSection(
  nav_msgs::msg::Path::_poses_type::const_iterator begin,
  nav_msgs::msg::Path::_poses_type::const_iterator end,
  const geometry_msgs::msg::Point & position, StraightSection & section)
{
  constexpr double horizon = 1.20;
  constexpr double path_tolerance = 0.025;
  if (begin == end) {
    return false;
  }

  const auto & start = begin->pose.position;
  auto chord_end = std::next(begin);
  double length = 0.0;
  double dx = 0.0, dy = 0.0;
  for (; chord_end != end; ++chord_end) {
    const auto & previous = std::prev(chord_end)->pose.position;
    const auto & point = chord_end->pose.position;
    const double sx = point.x - previous.x, sy = point.y - previous.y;
    const double segment = std::hypot(sx, sy);
    if (length + segment >= horizon) {
      const double fraction = (horizon - length) / segment;
      dx = previous.x - start.x + sx * fraction;
      dy = previous.y - start.y + sy * fraction;
      break;
    }
    length += segment;
  }
  if (chord_end == end) {
    return false;
  }

  const double chord = std::hypot(dx, dy);
  if (chord < horizon - path_tolerance) {
    return false;
  }
  const double c = dx / chord, s = dy / chord;
  double last_along = 0.0;
  for (auto it = std::next(begin); it != chord_end; ++it) {
    const auto & point = it->pose.position;
    const double x = point.x - start.x, y = point.y - start.y;
    const double along = c * x + s * y;
    if (along < last_along || std::abs(c * y - s * x) > path_tolerance) {
      return false;
    }
    last_along = along;
  }

  section = {std::atan2(dy, dx), c * (position.y - start.y) - s * (position.x - start.x)};
  return true;
}

inline double bounded(double value, double magnitude)
{
  return std::max(-magnitude, std::min(magnitude, value));
}

inline double angleDifference(double target, double current)
{
  return std::remainder(target - current, 2.0 * M_PI);
}

inline double deadband(double value, double width)
{
  return std::copysign(std::max(0.0, std::abs(value) - width), value);
}

inline double slew(double target, double previous, double change)
{
  return previous + bounded(target - previous, change);
}

// Sample fixed distances along the route so the preview is independent of
// waypoint density. A clear change in direction requests braking before RPP's
// nearer tracking point reaches the corner.
inline double upcomingTurnSpeedLimit(
  nav_msgs::msg::Path::_poses_type::const_iterator begin,
  nav_msgs::msg::Path::_poses_type::const_iterator end)
{
  constexpr double spacing = 0.20, horizon = 1.80, bend_angle = 0.28;
  if (begin == end) {
    return std::numeric_limits<double>::infinity();
  }
  auto previous_sample = begin->pose.position;
  double distance = 0.0, next_sample = spacing, initial_yaw = 0.0, previous_deviation = 0.0;
  for (auto it = std::next(begin); it != end && next_sample <= horizon; ++it) {
    const auto & from = std::prev(it)->pose.position;
    const auto & to = it->pose.position;
    const double dx = to.x - from.x, dy = to.y - from.y;
    const double segment = std::hypot(dx, dy);
    while (segment > 0.0 && next_sample <= horizon && next_sample <= distance + segment) {
      const double fraction = (next_sample - distance) / segment;
      const double x = from.x + fraction * dx, y = from.y + fraction * dy;
      const double yaw = std::atan2(y - previous_sample.y, x - previous_sample.x);
      if (next_sample == spacing) {
        initial_yaw = yaw;
      }
      const double deviation = std::abs(angleDifference(yaw, initial_yaw));
      if (deviation >= bend_angle) {
        const double crossing = (bend_angle - previous_deviation) / (deviation - previous_deviation);
        const double braking_distance = std::max(0.0, next_sample - (3.0 - crossing) * spacing - 0.15);
        return std::sqrt(0.20 * 0.20 + 2 * 0.18 * braking_distance);
      }
      previous_deviation = deviation;
      previous_sample.x = x;
      previous_sample.y = y;
      next_sample += spacing;
    }
    distance += segment;
  }
  return std::numeric_limits<double>::infinity();
}

struct ForwardCommand
{
  double linear;
  double angular;
};

inline ForwardCommand smoothForwardCommand(
  ForwardCommand target, ForwardCommand previous, double speed_limit, double angular_accel,
  double dt)
{
  if (target.linear <= 0.0) {
    return target;
  }
  constexpr double linear_accel = 0.55;
  constexpr double angular_time_constant = 0.10;
  const double linear = std::min(
    {target.linear, speed_limit, std::max(previous.linear, 0.0) + linear_accel * dt});
  const double target_angular = target.angular * linear / target.linear;
  // Enter forward motion with rolling curvature, independent of any in-place
  // turn command. A lower speed cap also reduces the retained angular command.
  const double angular = previous.linear > 0.0 ?
    previous.angular * std::min(1.0, linear / previous.linear) : 0.0;
  const double filtered = angular + dt / (angular_time_constant + dt) * (target_angular - angular);
  return {linear, slew(filtered, angular, angular_accel * dt)};
}

class StraightHeading
{
public:
  bool active() const {return active_;}
  void reset() {active_ = false;}

  bool update(
    const StraightSection & route, double map_yaw, double odom_yaw,
    double yaw_rate, double dt)
  {
    map_error_ = angleDifference(route.yaw, map_yaw);
    // Keep the estimator through ordinary corrections. Release it when the
    // route changes direction or the reported pose no longer fits the route.
    if (active_ && (std::abs(angleDifference(route.yaw, route_yaw_)) > 0.30 ||
      std::abs(map_error_) > 0.75 || std::abs(route.cross_track) > 0.65))
    {
      reset();
    }
    if (!active_ && (std::abs(map_error_) > 0.35 || std::abs(route.cross_track) > 0.40)) {
      return false;
    }

    if (!active_) {
      estimated_yaw_ = map_yaw;
      previous_odom_yaw_ = odom_yaw;
      cross_track_ = route.cross_track;
      lateral_heading_ = 0.0;
      yaw_rate_ = yaw_rate;
      route_yaw_ = route.yaw;
      active_ = true;
    }

    // Use fast odom increments between matches. Blend the signed map yaw
    // residual into the estimate so a sustained odom bias cannot keep the
    // controller turning after the chassis has passed the route heading.
    estimated_yaw_ += angleDifference(odom_yaw, previous_odom_yaw_);
    previous_odom_yaw_ = odom_yaw;
    const double innovation = angleDifference(map_yaw, estimated_yaw_);
    estimated_yaw_ += dt / (0.65 + dt) * bounded(innovation, 0.25);
    estimated_yaw_ = std::remainder(estimated_yaw_, 2.0 * M_PI);

    cross_track_ += dt / (1.2 + dt) * (route.cross_track - cross_track_);
    const double lateral_target = -std::atan2(deadband(cross_track_, 0.08), 1.6);
    lateral_heading_ = slew(bounded(lateral_target, 0.16), lateral_heading_, 0.08 * dt);
    yaw_rate_ += dt / (0.25 + dt) * bounded(yaw_rate - yaw_rate_, 0.10);
    error_ = angleDifference(route.yaw + lateral_heading_, estimated_yaw_);
    return true;
  }

  double error() const {return error_;}
  double mapError() const {return map_error_;}
  double steering(double wheel_trim_angular = 0.0) const
  {
    const double command = 1.30 * deadband(error_, 0.015) - 0.20 * yaw_rate_ + wheel_trim_angular;
    const double map_tracking_error = angleDifference(map_error_ + lateral_heading_, 0.0);
    // Ease out opposing steering before the hard 0.06 rad disagreement limit.
    if (command * map_tracking_error < 0.0) {
      const double blend = std::max(0.0, std::min(1.0, (std::abs(map_tracking_error) - 0.04) / 0.02));
      return command * (1.0 - blend * blend * (3.0 - 2.0 * blend));
    }
    return command;
  }

private:
  bool active_{false};
  double estimated_yaw_{0.0};
  double previous_odom_yaw_{0.0};
  double route_yaw_{0.0};
  double cross_track_{0.0};
  double lateral_heading_{0.0};
  double yaw_rate_{0.0};
  double error_{0.0};
  double map_error_{0.0};
};

inline double wheelTrimAngular(double linear, double trim, double track)
{
  return linear * trim / track;
}
}  // namespace traymover_robot_nav

#endif  // TRAYMOVER_ROBOT_NAV__STRAIGHT_TRACKING_HPP_

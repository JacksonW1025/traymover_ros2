#ifndef TRAYMOVER_ROBOT_NAV__STRAIGHT_PATH_HPP_
#define TRAYMOVER_ROBOT_NAV__STRAIGHT_PATH_HPP_

#include <cmath>
#include <cstddef>
#include <vector>

#include "nav_msgs/msg/path.hpp"

namespace nav2_costmap_2d
{
class Costmap2D;
}

namespace traymover_robot_nav
{
inline nav_msgs::msg::Path straightPath(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal, double spacing)
{
  nav_msgs::msg::Path path;
  path.header = start.header;
  const auto & from = start.pose.position;
  const auto & to = goal.pose.position;
  const double dx = to.x - from.x, dy = to.y - from.y;
  const auto steps = static_cast<std::size_t>(std::ceil(std::hypot(dx, dy) / spacing));
  auto point = start;
  const double half_yaw = 0.5 * std::atan2(dy, dx);
  point.pose.orientation.x = point.pose.orientation.y = 0.0;
  point.pose.orientation.z = std::sin(half_yaw);
  point.pose.orientation.w = std::cos(half_yaw);
  path.poses.reserve(steps + 1);
  for (std::size_t i = 0; i < steps; ++i) {
    const double fraction = static_cast<double>(i) / steps;
    point.pose.position.x = from.x + fraction * dx;
    point.pose.position.y = from.y + fraction * dy;
    point.pose.position.z = from.z + fraction * (to.z - from.z);
    path.poses.push_back(point);
  }
  path.poses.push_back(goal);
  path.poses.back().header = path.header;
  return path;
}

bool straightPathClear(
  const nav2_costmap_2d::Costmap2D & map, const nav_msgs::msg::Path & path,
  const geometry_msgs::msg::PoseStamped & start,
  const std::vector<geometry_msgs::msg::Point> & footprint);
}  // namespace traymover_robot_nav

#endif  // TRAYMOVER_ROBOT_NAV__STRAIGHT_PATH_HPP_

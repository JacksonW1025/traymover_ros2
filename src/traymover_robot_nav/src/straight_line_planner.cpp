#include <algorithm>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_navfn_planner/navfn_planner.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "straight_path.hpp"

namespace traymover_robot_nav
{
namespace
{
using nav2_costmap_2d::Costmap2D;
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using geometry_msgs::msg::Point;
using geometry_msgs::msg::PoseStamped;
using Poses = std::vector<PoseStamped>;

// Allow small cost quantization differences between NavFn samples and the chord.
constexpr int kInflationCostTolerance = 3;

struct Cell
{
  unsigned int x{};
  unsigned int y{};
};

Point interpolate(const Point & from, const Point & to, double fraction)
{
  Point point;
  point.x = from.x + fraction * (to.x - from.x);
  point.y = from.y + fraction * (to.y - from.y);
  point.z = from.z + fraction * (to.z - from.z);
  return point;
}

int pointCost(const Costmap2D & map, const Point & point)
{
  Cell cell;
  if (!map.worldToMap(point.x, point.y, cell.x, cell.y)) {
    return nav2_costmap_2d::NO_INFORMATION;
  }
  return map.getCost(cell.x, cell.y);
}

bool overlapsCell(
  double x, double y, double cell_radius,
  const std::vector<Point> & footprint)
{
  bool inside = false;
  for (std::size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const auto & a = footprint[j];
    const auto & b = footprint[i];
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length_sq = dx * dx + dy * dy;
    if (length_sq > 0.0) {
      const double along = ((x - a.x) * dx + (y - a.y) * dy) / length_sq;
      const double t = std::max(0.0, std::min(1.0, along));
      if (std::hypot(x - a.x - t * dx, y - a.y - t * dy) <= cell_radius) {
        return true;
      }
    }
    if ((a.y > y) != (b.y > y) && x < a.x + (y - a.y) * dx / dy) {
      inside = !inside;
    }
  }
  return inside;
}

bool footprintClear(
  const Costmap2D & map, const Point & point, double yaw,
  const std::vector<Point> & footprint, double radius)
{
  if (pointCost(map, point) >= INSCRIBED_INFLATED_OBSTACLE) {
    return false;
  }
  unsigned int min_x, min_y, max_x, max_y;
  if (!map.worldToMap(point.x - radius, point.y - radius, min_x, min_y) ||
    !map.worldToMap(point.x + radius, point.y + radius, max_x, max_y))
  {
    return false;
  }
  const double c = std::cos(yaw), s = std::sin(yaw);
  // Include half a cell diagonal and the travel between successive samples.
  const double cell_radius = map.getResolution() * (std::sqrt(0.5) + 0.25);
  for (unsigned int y = min_y; y <= max_y; ++y) {
    for (unsigned int x = min_x; x <= max_x; ++x) {
      if (map.getCost(x, y) < nav2_costmap_2d::LETHAL_OBSTACLE) {
        continue;
      }
      double wx, wy;
      map.mapToWorld(x, y, wx, wy);
      wx -= point.x;
      wy -= point.y;
      if (overlapsCell(c * wx + s * wy, c * wy - s * wx, cell_radius, footprint)) {
        return false;
      }
    }
  }
  return true;
}

bool canStraighten(
  const Costmap2D & map, const Point & from, const Point & to, std::size_t steps,
  const std::vector<int> & costs, std::size_t first, std::size_t last)
{
  double original_sum = 0.0;
  for (std::size_t i = first; i <= last; ++i) {
    if (costs[i] >= INSCRIBED_INFLATED_OBSTACLE) {
      return false;
    }
    original_sum += costs[i];
  }
  constexpr std::size_t kLocalCostWindow = 4;
  double shortcut_sum = 0.0;
  Cell previous;
  for (std::size_t i = 0; i <= steps; ++i) {
    const double fraction = static_cast<double>(i) / steps;
    const auto point = interpolate(from, to, fraction);
    Cell current;
    if (!map.worldToMap(point.x, point.y, current.x, current.y)) {
      return false;
    }
    const int cost = map.getCost(current.x, current.y);
    // Bound each chord sample by the local NavFn cost around the corresponding
    // progress rather than the segment-wide peak, so a high-cost start/end
    // cannot pull a chord across the inside of a turn toward an inner corner.
    const auto center = first + static_cast<std::size_t>(std::llround(fraction * (last - first)));
    const std::size_t lo = center > first + kLocalCostWindow ? center - kLocalCostWindow : first;
    const std::size_t hi = std::min(last, center + kLocalCostWindow);
    int local_peak = 0;
    for (std::size_t k = lo; k <= hi; ++k) {
      local_peak = std::max(local_peak, costs[k]);
    }
    const int max_cost = std::min(
      local_peak + kInflationCostTolerance, int{INSCRIBED_INFLATED_OBSTACLE} - 1);
    if (cost > max_cost) {
      return false;
    }
    // Samples are at most half a cell apart. A diagonal transition can
    // cross either side cell, so both must be known and traversable.
    if (i > 0 && current.x != previous.x && current.y != previous.y &&
      (map.getCost(previous.x, current.y) >= INSCRIBED_INFLATED_OBSTACLE ||
      map.getCost(current.x, previous.y) >= INSCRIBED_INFLATED_OBSTACLE))
    {
      return false;
    }
    shortcut_sum += cost;
    previous = current;
  }
  return shortcut_sum / (steps + 1) <=
         original_sum / (last - first + 1) + kInflationCostTolerance;
}

std::size_t splitAtBend(const Poses & poses, std::size_t first, std::size_t last)
{
  const auto & from = poses[first].pose.position;
  const auto & to = poses[last].pose.position;
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  const std::size_t span = last - first;
  std::size_t split = first + span / 2;
  double largest_deviation = 0.0;
  // Keep subdivisions balanced even if the largest bend is near an endpoint.
  const std::size_t margin = std::max<std::size_t>(1, span / 4);
  for (std::size_t i = first + margin; i <= last - margin; ++i) {
    const auto & point = poses[i].pose.position;
    const double deviation = std::abs(dx * (point.y - from.y) - dy * (point.x - from.x));
    if (deviation > largest_deviation) {
      largest_deviation = deviation;
      split = i;
    }
  }
  return split;
}

void appendStraightened(
  const Costmap2D & map, const Poses & poses, const std::vector<int> & costs,
  std::size_t first, std::size_t last, Poses & result)
{
  if (last == first + 1) {
    result.push_back(poses[last]);
    return;
  }

  const auto & from = poses[first].pose.position;
  const auto & to = poses[last].pose.position;
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  const double distance = std::hypot(dx, dy);
  if (distance > 0.0) {
    const auto steps = static_cast<std::size_t>(std::ceil(distance / (0.5 * map.getResolution())));
    if (canStraighten(map, from, to, steps, costs, first, last)) {
      PoseStamped point = poses[first];
      const double half_yaw = 0.5 * std::atan2(dy, dx);
      point.pose.orientation.x = 0.0;
      point.pose.orientation.y = 0.0;
      point.pose.orientation.z = std::sin(half_yaw);
      point.pose.orientation.w = std::cos(half_yaw);
      // RPP still needs dense path samples for its lookahead and pruning.
      for (std::size_t i = 1; i < steps; ++i) {
        point.pose.position = interpolate(from, to, static_cast<double>(i) / steps);
        result.push_back(point);
      }
      result.push_back(poses[last]);
      return;
    }
  }

  const auto split = splitAtBend(poses, first, last);
  appendStraightened(map, poses, costs, first, split, result);
  appendStraightened(map, poses, costs, split, last, result);
}
}  // namespace

bool straightPathClear(
  const Costmap2D & map, const nav_msgs::msg::Path & path, const PoseStamped & start,
  const std::vector<Point> & footprint)
{
  if (path.poses.size() < 2 || footprint.size() < 3) {
    return false;
  }
  double radius = 0.0;
  for (const auto & vertex : footprint) {
    radius = std::max(radius, std::hypot(vertex.x, vertex.y));
  }
  if (radius == 0.0) {
    return false;
  }
  const double extent = radius + map.getResolution();
  const auto clear = [&](const Point & point, double yaw) {
      return footprintClear(map, point, yaw, footprint, extent);
    };
  const double yaw = tf2::getYaw(path.poses.front().pose.orientation);
  const auto turn_clear = [&](const PoseStamped & pose) {
      const double change = std::remainder(tf2::getYaw(pose.pose.orientation) - yaw, 2 * M_PI);
      const double max_step = std::min(0.04, 0.5 * map.getResolution() / radius);
      const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(change) / max_step)));
      for (int i = 0; i <= steps; ++i) {
        if (!clear(pose.pose.position, yaw + change * i / steps)) {
          return false;
        }
      }
      return true;
    };
  return turn_clear(start) && turn_clear(path.poses.back()) &&
         std::all_of(path.poses.begin(), path.poses.end(), [&](const auto & pose) {
           return clear(pose.pose.position, yaw);
         });
}

class StraightLinePlanner : public nav2_navfn_planner::NavfnPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    costmap_ros_ = costmap_ros;
    auto node = parent.lock();
    const auto key = name + ".prefer_direct_path";
    if (!node->has_parameter(key)) {
      node->declare_parameter(key, true);
    }
    prefer_direct_path_ = node->get_parameter(key).as_bool();
    NavfnPlanner::configure(parent, std::move(name), std::move(tf), std::move(costmap_ros));
  }

  nav_msgs::msg::Path createPlan(const PoseStamped & start, const PoseStamped & goal) override
  {
    auto & map = *costmap_ros_->getCostmap();
    if (prefer_direct_path_ && !use_final_approach_orientation_ &&
      start.header.frame_id == costmap_ros_->getGlobalFrameID() &&
      start.header.frame_id == goal.header.frame_id)
    {
      std::lock_guard<Costmap2D::mutex_t> lock(*map.getMutex());
      if (pointCost(map, start.pose.position) < INSCRIBED_INFLATED_OBSTACLE &&
        pointCost(map, goal.pose.position) < INSCRIBED_INFLATED_OBSTACLE)
      {
        auto origin = start;
        origin.header.stamp = clock_->now();
        auto direct = straightPath(origin, goal, 0.5 * map.getResolution());
        if (straightPathClear(map, direct, start, costmap_ros_->getRobotFootprint())) {
          return direct;
        }
      }
    }

    auto path = NavfnPlanner::createPlan(start, goal);
    if (path.poses.size() < 3) {
      return path;
    }

    std::lock_guard<Costmap2D::mutex_t> lock(*map.getMutex());
    std::vector<int> costs;
    costs.reserve(path.poses.size());
    for (const auto & pose : path.poses) {
      costs.push_back(pointCost(map, pose.pose.position));
    }

    Poses result;
    result.reserve(path.poses.size());
    result.push_back(path.poses.front());
    appendStraightened(map, path.poses, costs, 0, path.poses.size() - 1, result);
    path.poses = std::move(result);
    return path;
  }

private:
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  bool prefer_direct_path_{true};
};
}  // namespace traymover_robot_nav

PLUGINLIB_EXPORT_CLASS(traymover_robot_nav::StraightLinePlanner, nav2_core::GlobalPlanner)

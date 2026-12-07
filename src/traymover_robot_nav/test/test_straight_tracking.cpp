#include <cmath>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

#include "../src/straight_path.hpp"
#include "../src/straight_tracking.hpp"

using traymover_robot_nav::StraightHeading;
using traymover_robot_nav::StraightSection;
using traymover_robot_nav::smoothForwardCommand;
using traymover_robot_nav::straightPath;
using traymover_robot_nav::straightPathClear;
using traymover_robot_nav::straightSection;
using traymover_robot_nav::upcomingTurnSpeedLimit;
using traymover_robot_nav::wheelTrimAngular;

namespace
{
geometry_msgs::msg::PoseStamped pose(double x, double y)
{
  geometry_msgs::msg::PoseStamped result;
  result.header.frame_id = "map";
  result.pose.position.x = x;
  result.pose.position.y = y;
  result.pose.orientation.w = 1.0;
  return result;
}
}  // namespace

TEST(StraightPath, DensifiesTheChordAndPreservesTheExactGoal)
{
  const auto start = pose(3.0, -1.0);
  auto goal = pose(7.0, 1.0);
  goal.pose.orientation.w = 0.0;
  goal.pose.orientation.z = 1.0;
  const auto path = straightPath(start, goal, 0.05);
  EXPECT_EQ(path.poses.front().pose.position, start.pose.position);
  EXPECT_EQ(path.poses.back().pose, goal.pose);
  for (std::size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    EXPECT_LE(std::hypot(b.x - a.x, b.y - a.y), 0.05);
    EXPECT_NEAR(b.y, (b.x - start.pose.position.x) / 2.0 - 1.0, 1e-12);
  }
}

TEST(StraightTracking, RouteGeometryDoesNotDependOnReportedOffset)
{
  const auto path = straightPath(pose(0.0, 0.0), pose(2.0, 0.0), 0.025);
  StraightSection section;
  EXPECT_TRUE(straightSection(
      path.poses.begin(), path.poses.end(), pose(0.0, 0.17).pose.position, section));
  EXPECT_DOUBLE_EQ(section.yaw, 0.0);
  EXPECT_DOUBLE_EQ(section.cross_track, 0.17);
}

TEST(StraightPath, AllowsSoftCostsButRejectsObstaclesAndUnknownInsideTheFootprint)
{
  nav2_costmap_2d::Costmap2D map(120, 80, 0.05, 0.0, 0.0, 180);
  const auto start = pose(1.0, 1.0);
  const auto path = straightPath(start, pose(5.0, 1.0), 0.025);
  const std::vector<geometry_msgs::msg::Point> footprint = {
    pose(-0.40, -0.275).pose.position, pose(-0.40, 0.275).pose.position,
    pose(0.40, 0.275).pose.position, pose(0.40, -0.275).pose.position,
  };
  EXPECT_TRUE(straightPathClear(map, path, start, footprint));
  unsigned int x, y;
  ASSERT_TRUE(map.worldToMap(3.0, 1.20, x, y));
  map.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_FALSE(straightPathClear(map, path, start, footprint));
  map.setCost(x, y, nav2_costmap_2d::NO_INFORMATION);
  EXPECT_FALSE(straightPathClear(map, path, start, footprint));
}

TEST(StraightTracking, ReleasesBeforeBendsAndNearGoal)
{
  nav_msgs::msg::Path path;
  StraightSection section;
  const auto position = pose(0.0, 0.0).pose.position;
  path.poses = {pose(0.0, 0.0), pose(0.90, 0.0), pose(0.90, 2.0)};
  EXPECT_FALSE(straightSection(path.poses.begin(), path.poses.end(), position, section));
  path.poses = {pose(0.0, 0.0), pose(0.90, 0.0)};
  EXPECT_FALSE(straightSection(path.poses.begin(), path.poses.end(), position, section));
}

TEST(StraightTracking, RequestsBrakingEarlierForACloserTurn)
{
  nav_msgs::msg::Path path;
  path.poses = {pose(0.0, 0.0), pose(1.6, 0.0), pose(1.6, 1.0)};
  const auto distant = upcomingTurnSpeedLimit(path.poses.begin(), path.poses.end());
  path.poses = {pose(0.0, 0.0), pose(0.60, 0.0), pose(0.60, 1.0)};
  const auto near = upcomingTurnSpeedLimit(path.poses.begin(), path.poses.end());
  EXPECT_LT(near, 0.45);
  EXPECT_GT(distant, near);

  path.poses = {pose(0.0, 0.0), pose(0.17, 0.0), pose(0.60, 0.0), pose(0.60, 1.0)};
  EXPECT_NEAR(upcomingTurnSpeedLimit(path.poses.begin(), path.poses.end()), near, 1e-9);
  path.poses = {pose(0.0, 0.0), pose(2.0, 0.0)};
  EXPECT_TRUE(std::isinf(upcomingTurnSpeedLimit(path.poses.begin(), path.poses.end())));
}

TEST(StraightTracking, RampsFromAStoppedTurnWithoutCarryingItsAngularCommand)
{
  const auto first = smoothForwardCommand({0.5, -0.1}, {0.0, 0.2}, 0.5, 0.35, 0.05);
  EXPECT_NEAR(first.linear, 0.0275, 1e-9);
  EXPECT_LT(first.angular, 0.0);
  EXPECT_GT(first.angular, -0.01);
  const auto next = smoothForwardCommand({0.5, -0.1}, first, 0.5, 0.35, 0.05);
  EXPECT_NEAR(next.linear, 0.055, 1e-9);
  EXPECT_LT(next.angular, first.angular);
}

TEST(StraightTracking, AppliesLowerSpeedCapsAndStopsImmediately)
{
  const auto curve = smoothForwardCommand({0.5, 0.10}, {0.5, 0.10}, 0.30, 0.6, 0.05);
  EXPECT_DOUBLE_EQ(curve.linear, 0.30);
  EXPECT_NEAR(curve.angular, 0.06, 1e-9);
  const auto stop = smoothForwardCommand({0.0, 0.0}, curve, 0.3, 0.35, 0.05);
  EXPECT_DOUBLE_EQ(stop.linear, 0.0);
  EXPECT_DOUBLE_EQ(stop.angular, 0.0);
  const auto rotation = smoothForwardCommand({0.0, -0.20}, curve, 0.3, 0.35, 0.05);
  EXPECT_DOUBLE_EQ(rotation.angular, -0.20);
}

TEST(StraightTracking, LimitsTheEffectOfASingleYawRateSpike)
{
  StraightHeading heading;
  ASSERT_TRUE(heading.update({0.0, 0.0}, 0.0, 0.0, 0.0, 0.05));
  ASSERT_TRUE(heading.update({0.0, 0.0}, 0.0, 0.0, 0.19, 0.05));
  EXPECT_LT(std::abs(heading.steering()), 0.004);
}

TEST(StraightTracking, MapPoseStepsCannotSwitchModesOrCommandASuddenTurn)
{
  StraightHeading heading;
  ASSERT_TRUE(heading.update({0.0, 0.0}, 0.0, 0.0, 0.0, 0.05));
  for (double map_yaw : {0.04, -0.04, 0.12, -0.12}) {
    ASSERT_TRUE(heading.update({0.0, 0.096}, map_yaw, 0.0, 0.0, 0.05));
    EXPECT_LT(std::abs(heading.error()), 0.012);
    EXPECT_LT(std::abs(heading.steering()), 0.005);
  }
}

TEST(StraightTracking, CorrectsPhysicalYawInOdomEvenWhenMapYawStaysConstant)
{
  StraightHeading heading;
  ASSERT_TRUE(heading.update({0.0, 0.0}, 0.0, 0.0, 0.0, 0.05));
  ASSERT_TRUE(heading.update({0.0, 0.0}, 0.0, 0.05, 0.03, 0.05));
  EXPECT_LT(heading.steering(), -0.035);
  heading.reset();
  ASSERT_TRUE(heading.update({0.0, 0.0}, 0.0, 0.05, 0.0, 0.05));
  EXPECT_DOUBLE_EQ(heading.steering(), 0.0);
}

TEST(StraightTracking, MapCrossTrackCorrectionIsFilteredAndSteersTowardTheRoute)
{
  StraightHeading heading;
  ASSERT_TRUE(heading.update({0.0, 0.0}, 0.0, 0.0, 0.0, 0.05));
  ASSERT_TRUE(heading.update({0.0, 0.30}, 0.0, 0.0, 0.0, 0.05));
  EXPECT_DOUBLE_EQ(heading.steering(), 0.0);
  for (int i = 0; i < 60; ++i) {
    ASSERT_TRUE(heading.update({0.0, 0.30}, 0.0, 0.0, 0.0, 0.05));
  }
  EXPECT_LT(heading.steering(), -0.005);
  EXPECT_GE(heading.error(), -0.16);
}

TEST(StraightTracking, StopsCommandingRightWhenMapShowsTheRobotHasTurnedPastTheRoute)
{
  StraightHeading heading;
  ASSERT_TRUE(heading.update({0.015, 0.0}, 0.205, 0.0, 0.0, 0.05));
  EXPECT_LT(heading.steering(), -0.1);

  // Odom saw only 0.04 rad of the turn, while later map matches put the
  // heading to the right of the route. The next correction must go left.
  ASSERT_TRUE(heading.update({0.015, 0.0}, -0.12, -0.04, 0.0, 0.05));
  EXPECT_DOUBLE_EQ(heading.steering(), 0.0);
  for (int i = 0; i < 19; ++i) {
    ASSERT_TRUE(heading.update({0.015, 0.0}, -0.12, -0.04, 0.0, 0.05));
  }
  EXPECT_GT(heading.steering(), 0.05);
}

TEST(StraightTracking, MirrorsLeftAndRightCorrectionsAcrossTheAngleWrap)
{
  constexpr double route_yaw = M_PI - 0.025;
  StraightHeading left, right;
  ASSERT_TRUE(left.update({route_yaw, 0.0}, -M_PI + 0.055, 0.0, 0.0, 0.05));
  ASSERT_TRUE(right.update({route_yaw, 0.0}, M_PI - 0.105, 0.0, 0.0, 0.05));
  EXPECT_LT(left.steering(), 0.0);
  EXPECT_GT(right.steering(), 0.0);
  EXPECT_NEAR(left.steering(), -right.steering(), 1e-12);
}

TEST(StraightTracking, LeavesHeadingHoldForABigRouteDirectionChange)
{
  StraightHeading heading;
  ASSERT_TRUE(heading.update({0.0, 0.0}, 0.0, 0.0, 0.0, 0.05));
  EXPECT_FALSE(heading.update({0.7, 0.0}, 0.0, 0.0, 0.0, 0.05));
  ASSERT_TRUE(heading.update({0.7, 0.0}, 0.69, 0.69, 0.0, 0.05));
  EXPECT_DOUBLE_EQ(heading.steering(), 0.0);
}

TEST(StraightTracking, PositiveTrimAddsRightWheelSpeedRelativeToLeft)
{
  constexpr double track = 0.455;
  constexpr double speed = 0.35;
  const double yaw_rate = wheelTrimAngular(speed, 0.02, track);
  const double left = speed - 0.5 * track * yaw_rate;
  const double right = speed + 0.5 * track * yaw_rate;
  EXPECT_NEAR(right - left, 0.02 * speed, 1e-12);
  EXPECT_EQ(wheelTrimAngular(speed, 0.0, track), 0.0);
}

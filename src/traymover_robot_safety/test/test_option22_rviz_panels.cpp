#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

#include "traymover_robot_safety/option22_camera_panel.hpp"
#include "traymover_robot_safety/option22_lidar_panel.hpp"
#include "traymover_robot_safety/option22_map_follow_panel.hpp"

namespace safety = traymover_robot_safety;

TEST(Option22CameraPanel, ConvertsRgb8AndBgr8AndMono8Safely)
{
  sensor_msgs::msg::Image rgb;
  rgb.width = 2;
  rgb.height = 1;
  rgb.encoding = "rgb8";
  rgb.step = 6;
  rgb.data = {10, 20, 30, 200, 150, 100};

  const QImage rgb_img = safety::convertRosImageToQImage(rgb);
  ASSERT_FALSE(rgb_img.isNull());
  EXPECT_EQ(rgb_img.width(), 2);
  EXPECT_EQ(rgb_img.height(), 1);
  EXPECT_EQ(rgb_img.pixelColor(0, 0), QColor(10, 20, 30));
  EXPECT_EQ(rgb_img.pixelColor(1, 0), QColor(200, 150, 100));

  sensor_msgs::msg::Image rgb_2x2;
  rgb_2x2.width = 2;
  rgb_2x2.height = 2;
  rgb_2x2.encoding = "rgb8";
  rgb_2x2.step = 6;
  rgb_2x2.data = {
    1, 2, 3, 4, 5, 6,
    7, 8, 9, 10, 11, 12,
  };
  const QImage rot_img = safety::convertRosImageToQImage(rgb_2x2, true);
  ASSERT_FALSE(rot_img.isNull());
  EXPECT_EQ(rot_img.pixelColor(0, 0), QColor(10, 11, 12));
  EXPECT_EQ(rot_img.pixelColor(1, 0), QColor(7, 8, 9));
  EXPECT_EQ(rot_img.pixelColor(0, 1), QColor(4, 5, 6));
  EXPECT_EQ(rot_img.pixelColor(1, 1), QColor(1, 2, 3));

  sensor_msgs::msg::Image bgr = rgb;
  bgr.encoding = "bgr8";
  const QImage bgr_img = safety::convertRosImageToQImage(bgr);
  ASSERT_FALSE(bgr_img.isNull());
  EXPECT_EQ(bgr_img.pixelColor(0, 0), QColor(30, 20, 10));
  EXPECT_EQ(bgr_img.pixelColor(1, 0), QColor(100, 150, 200));

  sensor_msgs::msg::Image mono;
  mono.width = 2;
  mono.height = 1;
  mono.encoding = "mono8";
  mono.step = 2;
  mono.data = {42, 210};
  const QImage mono_img = safety::convertRosImageToQImage(mono);
  ASSERT_FALSE(mono_img.isNull());
  EXPECT_EQ(qGray(mono_img.pixel(0, 0)), 42);
  EXPECT_EQ(qGray(mono_img.pixel(1, 0)), 210);
}

TEST(Option22CameraPanel, RejectsTruncatedOrUnsupportedImages)
{
  sensor_msgs::msg::Image truncated;
  truncated.width = 4;
  truncated.height = 2;
  truncated.encoding = "rgb8";
  truncated.step = 12;
  truncated.data.resize(10, 0);
  EXPECT_TRUE(safety::convertRosImageToQImage(truncated).isNull());

  sensor_msgs::msg::Image depth16;
  depth16.width = 2;
  depth16.height = 1;
  depth16.encoding = "16UC1";
  depth16.step = 4;
  depth16.data.resize(4, 0);
  EXPECT_TRUE(safety::convertRosImageToQImage(depth16).isNull());
}

TEST(Option22LidarPanel, ExtractsFinitePointsFiltersInvalidAndRespectsMaxPoints)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = 5;
  cloud.point_step = 16;
  cloud.row_step = cloud.width * cloud.point_step;

  auto make_field = [](const char * name, std::uint32_t offset) {
      sensor_msgs::msg::PointField f;
      f.name = name;
      f.offset = offset;
      f.datatype = sensor_msgs::msg::PointField::FLOAT32;
      f.count = 1;
      return f;
    };
  cloud.fields = {
    make_field("x", 0),
    make_field("y", 4),
    make_field("z", 8),
    make_field("intensity", 12),
  };

  struct RawPt { float x, y, z, i; };
  const std::vector<RawPt> raw = {
    {1.0F, 2.0F, 0.5F, 50.0F},
    {std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F, 10.0F},
    {3.0F, -1.5F, 1.2F, 120.0F},
    {500.0F, 0.0F, 0.0F, 5.0F},  // extreme outlier filtered
    {-2.0F, 0.5F, -0.2F, 80.0F},
  };
  cloud.data.resize(raw.size() * sizeof(RawPt));
  std::memcpy(cloud.data.data(), raw.data(), cloud.data.size());

  const auto pts = safety::extractLidarPoints(cloud, 100);
  ASSERT_EQ(pts.size(), 3U);
  EXPECT_FLOAT_EQ(pts[0].x, 1.0F);
  EXPECT_FLOAT_EQ(pts[0].intensity, 50.0F);
  EXPECT_FLOAT_EQ(pts[1].x, 3.0F);
  EXPECT_FLOAT_EQ(pts[1].y, -1.5F);
  EXPECT_FLOAT_EQ(pts[2].x, -2.0F);

  const auto downsampled = safety::extractLidarPoints(cloud, 2);
  EXPECT_LE(downsampled.size(), 2U);
}

TEST(Option22MapFollowPanel, ResolvesFollowStatesAndMessages)
{
  using Mode = safety::MapFollowMode;
  EXPECT_EQ(safety::resolveMapFollowMode(false, false), Mode::FreeView);
  EXPECT_EQ(safety::resolveMapFollowMode(false, true), Mode::FreeView);
  EXPECT_EQ(safety::resolveMapFollowMode(true, false), Mode::FollowingWaitingTf);
  EXPECT_EQ(safety::resolveMapFollowMode(true, true), Mode::FollowingLocked);

  EXPECT_TRUE(safety::formatMapFollowStatus(Mode::FreeView, "base_link").contains("Free view"));
  EXPECT_TRUE(
    safety::formatMapFollowStatus(Mode::FollowingLocked, "base_link").contains("base_link"));
  EXPECT_TRUE(
    safety::formatMapFollowStatus(Mode::FollowingWaitingTf, "base_link").contains("waiting"));
}

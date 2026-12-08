#ifndef TRAYMOVER_ROBOT_SAFETY__OPTION22_LIDAR_PANEL_HPP_
#define TRAYMOVER_ROBOT_SAFETY__OPTION22_LIDAR_PANEL_HPP_

#include <chrono>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <QLabel>
#include <QPoint>
#include <QPushButton>
#include <QTimer>
#include <QWidget>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/config.hpp"
#include "rviz_common/panel.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace traymover_robot_safety
{

struct LidarDisplayPoint
{
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  float intensity{0.0F};
};

/// Parse a PointCloud2 message into a bounded list of finite 3D points with optional intensity.
std::vector<LidarDisplayPoint> extractLidarPoints(
  const sensor_msgs::msg::PointCloud2 & msg,
  std::size_t max_points = 18000);

class LidarPointCloudCanvas : public QWidget
{
  Q_OBJECT

public:
  enum class ViewMode { Perspective3D, TopDown };
  enum class ColorMode { HeightZ, Intensity };

  explicit LidarPointCloudCanvas(QWidget * parent = nullptr);

  void setPoints(std::vector<LidarDisplayPoint> points, bool has_intensity);
  void setViewMode(ViewMode mode);
  void setColorMode(ColorMode mode);
  void resetView();
  double rangeMeters() const {return range_m_;}

protected:
  void paintEvent(QPaintEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void wheelEvent(QWheelEvent * event) override;

private:
  QPointF projectPoint(
    float x, float y, float z,
    double cx, double cy, double scale,
    double cos_yaw, double sin_yaw,
    double cos_pitch, double sin_pitch) const;

  std::vector<LidarDisplayPoint> points_;
  bool has_intensity_{false};
  ViewMode view_mode_{ViewMode::Perspective3D};
  ColorMode color_mode_{ColorMode::HeightZ};

  double yaw_rad_{0.0};
  double pitch_rad_{0.95};
  double range_m_{10.0};
  double pan_x_px_{0.0};
  double pan_y_px_{0.0};

  QPoint last_mouse_pos_;
  Qt::MouseButton drag_button_{Qt::NoButton};
};

class Option22LidarPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit Option22LidarPanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void refreshDisplay();
  void onViewMode3D();
  void onViewModeTop();
  void onColorModeHeight();
  void onColorModeIntensity();
  void onResetView();
  void applyDockLayout();

private:
  void subscribeToTopic();
  void onCloudMessage(const sensor_msgs::msg::PointCloud2::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;

  LidarPointCloudCanvas * canvas_{nullptr};
  QPushButton * btn_3d_{nullptr};
  QPushButton * btn_top_{nullptr};
  QPushButton * btn_height_{nullptr};
  QPushButton * btn_intensity_{nullptr};
  QPushButton * btn_reset_{nullptr};
  QLabel * status_label_{nullptr};
  QTimer * refresh_timer_{nullptr};

  std::string topic_{"/point_cloud_raw"};
  std::string dock_area_{"left"};
  bool show_status_{false};
  bool layout_applied_{false};

  std::mutex cloud_mutex_;
  std::vector<LidarDisplayPoint> latest_points_;
  bool latest_has_intensity_{false};
  std::size_t raw_point_count_{0};
  std::string frame_id_;
  bool has_new_cloud_{false};
  bool received_any_{false};
  double hz_estimate_{0.0};
  std::chrono::steady_clock::time_point last_cloud_time_{};
};

}  // namespace traymover_robot_safety

#endif  // TRAYMOVER_ROBOT_SAFETY__OPTION22_LIDAR_PANEL_HPP_

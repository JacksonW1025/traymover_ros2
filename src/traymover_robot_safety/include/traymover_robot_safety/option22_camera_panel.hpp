#ifndef TRAYMOVER_ROBOT_SAFETY__OPTION22_CAMERA_PANEL_HPP_
#define TRAYMOVER_ROBOT_SAFETY__OPTION22_CAMERA_PANEL_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <QImage>
#include <QLabel>
#include <QString>
#include <QTimer>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/config.hpp"
#include "rviz_common/panel.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace traymover_robot_safety
{

/// Convert a ROS Image message into a standalone Qt RGB/Grayscale QImage.
/// When rotate_180 is true, rotates the image by 180 degrees (horizontal + vertical flip).
/// Returns a null QImage if the encoding is unsupported or dimensions/data are invalid.
QImage convertRosImageToQImage(const sensor_msgs::msg::Image & msg, bool rotate_180 = false);

class Option22CameraPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit Option22CameraPanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

protected:
  void resizeEvent(QResizeEvent * event) override;

private Q_SLOTS:
  void refreshDisplay();
  void applyDockLayout();

private:
  void subscribeToTopic();
  void onImageMessage(const sensor_msgs::msg::Image::SharedPtr msg);
  void updateImagePixmap();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;

  QLabel * image_label_{nullptr};
  QLabel * status_label_{nullptr};
  QTimer * refresh_timer_{nullptr};

  std::string topic_{"/camera/camera/color/image_raw"};
  bool rotate_180_{true};
  bool show_status_{false};
  bool layout_applied_{false};

  std::mutex image_mutex_;
  QImage latest_image_;
  QImage displayed_image_;
  bool has_new_image_{false};
  bool received_any_{false};
  std::uint32_t frame_width_{0};
  std::uint32_t frame_height_{0};
  std::string frame_encoding_;
  double fps_estimate_{0.0};
  std::chrono::steady_clock::time_point last_frame_time_{};
};

}  // namespace traymover_robot_safety

#endif  // TRAYMOVER_ROBOT_SAFETY__OPTION22_CAMERA_PANEL_HPP_

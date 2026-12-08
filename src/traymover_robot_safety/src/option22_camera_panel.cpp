#include "traymover_robot_safety/option22_camera_panel.hpp"

#include <algorithm>
#include <cstring>

#include <QDockWidget>
#include <QMainWindow>
#include <QPixmap>
#include <QResizeEvent>
#include <QStatusBar>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_common/window_manager_interface.hpp"

namespace
{
constexpr int kRefreshIntervalMs = 66;  // ~15 Hz UI refresh
constexpr double kStaleTimeoutSec = 2.0;

inline std::uint8_t clampByte(int v)
{
  return static_cast<std::uint8_t>(std::clamp(v, 0, 255));
}
}  // namespace

namespace traymover_robot_safety
{

QImage convertRosImageToQImage(const sensor_msgs::msg::Image & msg, bool rotate_180)
{
  if (msg.width == 0 || msg.height == 0 || msg.step == 0) {
    return QImage();
  }
  const std::size_t required_bytes =
    static_cast<std::size_t>(msg.height) * static_cast<std::size_t>(msg.step);
  if (msg.data.size() < required_bytes) {
    return QImage();
  }

  const int width = static_cast<int>(msg.width);
  const int height = static_cast<int>(msg.height);
  const int step = static_cast<int>(msg.step);
  const auto & enc = msg.encoding;

  QImage out;
  if (enc == "rgb8" || enc == "8UC3") {
    if (msg.step < static_cast<std::uint32_t>(width) * 3U) {
      return QImage();
    }
    out = QImage(msg.data.data(), width, height, step, QImage::Format_RGB888).copy();
  } else if (enc == "bgr8") {
    if (msg.step < static_cast<std::uint32_t>(width) * 3U) {
      return QImage();
    }
    out = QImage(width, height, QImage::Format_RGB888);
    for (int y = 0; y < height; ++y) {
      const std::uint8_t * src = msg.data.data() + static_cast<std::size_t>(y) * msg.step;
      std::uint8_t * dst = out.scanLine(y);
      for (int x = 0; x < width; ++x) {
        dst[3 * x + 0] = src[3 * x + 2];
        dst[3 * x + 1] = src[3 * x + 1];
        dst[3 * x + 2] = src[3 * x + 0];
      }
    }
  } else if (enc == "rgba8" || enc == "8UC4") {
    if (msg.step < static_cast<std::uint32_t>(width) * 4U) {
      return QImage();
    }
    out = QImage(msg.data.data(), width, height, step, QImage::Format_RGBA8888).copy();
  } else if (enc == "bgra8") {
    if (msg.step < static_cast<std::uint32_t>(width) * 4U) {
      return QImage();
    }
    out = QImage(width, height, QImage::Format_RGBA8888);
    for (int y = 0; y < height; ++y) {
      const std::uint8_t * src = msg.data.data() + static_cast<std::size_t>(y) * msg.step;
      std::uint8_t * dst = out.scanLine(y);
      for (int x = 0; x < width; ++x) {
        dst[4 * x + 0] = src[4 * x + 2];
        dst[4 * x + 1] = src[4 * x + 1];
        dst[4 * x + 2] = src[4 * x + 0];
        dst[4 * x + 3] = src[4 * x + 3];
      }
    }
  } else if (enc == "mono8" || enc == "8UC1") {
    if (msg.step < static_cast<std::uint32_t>(width)) {
      return QImage();
    }
    out = QImage(msg.data.data(), width, height, step, QImage::Format_Grayscale8).copy();
  } else if (enc == "yuyv" || enc == "yuv422_yuy2") {
    if (msg.step < static_cast<std::uint32_t>(width) * 2U) {
      return QImage();
    }
    out = QImage(width, height, QImage::Format_RGB888);
    for (int y = 0; y < height; ++y) {
      const std::uint8_t * src = msg.data.data() + static_cast<std::size_t>(y) * msg.step;
      std::uint8_t * dst = out.scanLine(y);
      for (int x = 0; x + 1 < width; x += 2) {
        const int y0 = src[2 * x + 0];
        const int u = src[2 * x + 1] - 128;
        const int y1 = src[2 * x + 2];
        const int v = src[2 * x + 3] - 128;
        const int r_off = (359 * v) >> 8;
        const int g_off = (-88 * u - 183 * v) >> 8;
        const int b_off = (454 * u) >> 8;
        dst[3 * x + 0] = clampByte(y0 + r_off);
        dst[3 * x + 1] = clampByte(y0 + g_off);
        dst[3 * x + 2] = clampByte(y0 + b_off);
        dst[3 * (x + 1) + 0] = clampByte(y1 + r_off);
        dst[3 * (x + 1) + 1] = clampByte(y1 + g_off);
        dst[3 * (x + 1) + 2] = clampByte(y1 + b_off);
      }
    }
  }

  if (out.isNull()) {
    return out;
  }
  return rotate_180 ? out.mirrored(true, true) : out;
}

Option22CameraPanel::Option22CameraPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout;
  layout->setContentsMargins(4, 4, 4, 4);
  layout->setSpacing(4);

  image_label_ = new QLabel("Waiting for camera...");
  image_label_->setAlignment(Qt::AlignCenter);
  image_label_->setMinimumSize(280, 180);
  image_label_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  image_label_->setStyleSheet(
    "QLabel { background-color: #14171c; color: #9aa5b1; border: 1px solid #2d333b; }");
  layout->addWidget(image_label_, 1);

  status_label_ = new QLabel(QString::fromStdString("Topic: " + topic_ + " (waiting)"));
  status_label_->setStyleSheet("QLabel { color: #b8c2cc; font-size: 11px; }");
  status_label_->setWordWrap(true);
  status_label_->setVisible(show_status_);
  layout->addWidget(status_label_);

  setLayout(layout);

  refresh_timer_ = new QTimer(this);
  connect(refresh_timer_, SIGNAL(timeout()), this, SLOT(refreshDisplay()));
  refresh_timer_->start(kRefreshIntervalMs);
}

void Option22CameraPanel::onInitialize()
{
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    status_label_->setText("RViz ROS node unavailable");
    return;
  }
  node_ = abstraction->get_raw_node();
  subscribeToTopic();
  QTimer::singleShot(0, this, SLOT(applyDockLayout()));
}

void Option22CameraPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString topic_val;
  if (config.mapGetString("Topic", &topic_val) && !topic_val.trimmed().isEmpty()) {
    topic_ = topic_val.trimmed().toStdString();
    if (node_) {
      subscribeToTopic();
    }
  }
  bool rotate_val = rotate_180_;
  if (config.mapGetBool("Rotate 180", &rotate_val)) {
    rotate_180_ = rotate_val;
  }
  bool show_status_val = show_status_;
  if (config.mapGetBool("Show Status", &show_status_val)) {
    show_status_ = show_status_val;
    if (status_label_) {
      status_label_->setVisible(show_status_);
    }
  }
}

void Option22CameraPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Topic", QString::fromStdString(topic_));
  config.mapSetValue("Rotate 180", rotate_180_);
  config.mapSetValue("Show Status", show_status_);
}

void Option22CameraPanel::subscribeToTopic()
{
  if (!node_) {
    return;
  }
  image_sub_.reset();
  // BestEffort subscribes cleanly to both Reliable and BestEffort camera publishers.
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(2)).best_effort().durability_volatile();
  image_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
    topic_,
    qos,
    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
      this->onImageMessage(msg);
    });
  status_label_->setText(QString::fromStdString("Waiting for " + topic_));
}

void Option22CameraPanel::onImageMessage(const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  QImage image = convertRosImageToQImage(*msg, rotate_180_);
  if (image.isNull()) {
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(image_mutex_);
  if (received_any_) {
    const double dt = std::chrono::duration<double>(now - last_frame_time_).count();
    if (dt > 1e-4 && dt < 5.0) {
      const double inst_fps = 1.0 / dt;
      fps_estimate_ = (fps_estimate_ <= 0.0) ? inst_fps : (0.8 * fps_estimate_ + 0.2 * inst_fps);
    }
  }
  last_frame_time_ = now;
  received_any_ = true;
  frame_width_ = msg->width;
  frame_height_ = msg->height;
  frame_encoding_ = msg->encoding;
  latest_image_ = std::move(image);
  has_new_image_ = true;
}

void Option22CameraPanel::refreshDisplay()
{
  bool new_frame = false;
  bool received = false;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  double fps = 0.0;
  double age_sec = 0.0;

  {
    std::lock_guard<std::mutex> lock(image_mutex_);
    received = received_any_;
    width = frame_width_;
    height = frame_height_;
    fps = fps_estimate_;
    if (received) {
      age_sec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_frame_time_).count();
    }
    if (has_new_image_) {
      displayed_image_ = latest_image_;
      has_new_image_ = false;
      new_frame = true;
    }
  }

  if (new_frame) {
    updateImagePixmap();
  }

  if (!show_status_) {
    return;
  }

  if (!received) {
    status_label_->setText(QString::fromStdString("Waiting for " + topic_));
  } else if (age_sec > kStaleTimeoutSec) {
    status_label_->setText(
      QString("%1 | %2x%3 | stale (%4 s)")
      .arg(QString::fromStdString(topic_))
      .arg(width)
      .arg(height)
      .arg(age_sec, 0, 'f', 1));
  } else {
    status_label_->setText(
      QString("%1 | %2x%3 | %4 Hz")
      .arg(QString::fromStdString(topic_))
      .arg(width)
      .arg(height)
      .arg(fps, 0, 'f', 1));
  }
}

void Option22CameraPanel::updateImagePixmap()
{
  if (displayed_image_.isNull() || !image_label_) {
    return;
  }
  const QSize target = image_label_->contentsRect().size();
  if (target.width() <= 4 || target.height() <= 4) {
    return;
  }
  image_label_->setPixmap(
    QPixmap::fromImage(displayed_image_).scaled(
      target, Qt::KeepAspectRatio, Qt::SmoothTransformation));
}

void Option22CameraPanel::resizeEvent(QResizeEvent * event)
{
  rviz_common::Panel::resizeEvent(event);
  updateImagePixmap();
}

void Option22CameraPanel::applyDockLayout()
{
  if (layout_applied_ || !getDisplayContext() || !getDisplayContext()->getWindowManager()) {
    return;
  }
  auto * main_win = qobject_cast<QMainWindow *>(
    getDisplayContext()->getWindowManager()->getParentWindow());
  if (!main_win) {
    return;
  }
  QDockWidget * my_dock = nullptr;
  for (QWidget * w = parentWidget(); w != nullptr; w = w->parentWidget()) {
    if (auto * dock = qobject_cast<QDockWidget *>(w)) {
      my_dock = dock;
      break;
    }
  }
  if (!my_dock) {
    return;
  }
  layout_applied_ = true;

  main_win->setCorner(Qt::TopLeftCorner, Qt::LeftDockWidgetArea);
  main_win->setCorner(Qt::BottomLeftCorner, Qt::LeftDockWidgetArea);

  if (!show_status_ && main_win->statusBar()) {
    main_win->statusBar()->hide();
  }

  my_dock->setFloating(false);
  main_win->addDockWidget(Qt::LeftDockWidgetArea, my_dock);
}

}  // namespace traymover_robot_safety

PLUGINLIB_EXPORT_CLASS(traymover_robot_safety::Option22CameraPanel, rviz_common::Panel)

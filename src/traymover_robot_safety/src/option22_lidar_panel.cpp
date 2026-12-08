#include "traymover_robot_safety/option22_lidar_panel.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include <QDockWidget>
#include <QHBoxLayout>
#include <QMainWindow>
#include <QMouseEvent>
#include <QPainter>
#include <QPen>
#include <QVBoxLayout>
#include <QWheelEvent>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_common/window_manager_interface.hpp"

namespace
{
constexpr int kRefreshIntervalMs = 66;  // ~15 Hz UI refresh
constexpr double kStaleTimeoutSec = 2.0;
constexpr float kMaxCoordAbsM = 80.0F;
constexpr double kPi = 3.14159265358979323846;

bool readFieldAsFloat(
  const std::uint8_t * base,
  std::size_t point_step,
  std::uint32_t offset,
  std::uint8_t datatype,
  float & out)
{
  using PF = sensor_msgs::msg::PointField;
  switch (datatype) {
    case PF::FLOAT32: {
        if (offset + sizeof(float) > point_step) {return false;}
        float v = 0.0F;
        std::memcpy(&v, base + offset, sizeof(float));
        out = v;
        return true;
      }
    case PF::FLOAT64: {
        if (offset + sizeof(double) > point_step) {return false;}
        double v = 0.0;
        std::memcpy(&v, base + offset, sizeof(double));
        out = static_cast<float>(v);
        return true;
      }
    case PF::UINT16: {
        if (offset + sizeof(std::uint16_t) > point_step) {return false;}
        std::uint16_t v = 0;
        std::memcpy(&v, base + offset, sizeof(std::uint16_t));
        out = static_cast<float>(v);
        return true;
      }
    case PF::UINT8: {
        if (offset + sizeof(std::uint8_t) > point_step) {return false;}
        out = static_cast<float>(base[offset]);
        return true;
      }
    case PF::INT16: {
        if (offset + sizeof(std::int16_t) > point_step) {return false;}
        std::int16_t v = 0;
        std::memcpy(&v, base + offset, sizeof(std::int16_t));
        out = static_cast<float>(v);
        return true;
      }
    default:
      return false;
  }
}

QColor turboColor(float t)
{
  t = std::clamp(t, 0.0F, 1.0F);
  // Smooth blue -> cyan -> green -> yellow -> red gradient for height / intensity.
  float r = 0.0F;
  float g = 0.0F;
  float b = 0.0F;
  if (t < 0.25F) {
    const float u = t / 0.25F;
    r = 0.15F;
    g = 0.35F + 0.65F * u;
    b = 1.0F;
  } else if (t < 0.50F) {
    const float u = (t - 0.25F) / 0.25F;
    r = 0.15F + 0.15F * u;
    g = 1.0F;
    b = 1.0F - 0.85F * u;
  } else if (t < 0.75F) {
    const float u = (t - 0.50F) / 0.25F;
    r = 0.30F + 0.70F * u;
    g = 1.0F;
    b = 0.15F;
  } else {
    const float u = (t - 0.75F) / 0.25F;
    r = 1.0F;
    g = 1.0F - 0.75F * u;
    b = 0.15F;
  }
  return QColor(
    static_cast<int>(r * 255.0F),
    static_cast<int>(g * 255.0F),
    static_cast<int>(b * 255.0F));
}
}  // namespace

namespace traymover_robot_safety
{

std::vector<LidarDisplayPoint> extractLidarPoints(
  const sensor_msgs::msg::PointCloud2 & msg,
  std::size_t max_points)
{
  std::vector<LidarDisplayPoint> out;
  if (msg.point_step == 0 || msg.data.empty() || max_points == 0) {
    return out;
  }

  const sensor_msgs::msg::PointField * fx = nullptr;
  const sensor_msgs::msg::PointField * fy = nullptr;
  const sensor_msgs::msg::PointField * fz = nullptr;
  const sensor_msgs::msg::PointField * fi = nullptr;

  for (const auto & field : msg.fields) {
    if (field.name == "x") {fx = &field;}
    else if (field.name == "y") {fy = &field;}
    else if (field.name == "z") {fz = &field;}
    else if (field.name == "intensity" || field.name == "reflectivity") {fi = &field;}
  }
  if (!fx || !fy || !fz) {
    return out;
  }

  const std::size_t declared_points =
    static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  const std::size_t available_points = msg.data.size() / msg.point_step;
  const std::size_t total_points = std::min(declared_points, available_points);
  if (total_points == 0) {
    return out;
  }

  const std::size_t stride = std::max<std::size_t>(1, (total_points + max_points - 1) / max_points);
  out.reserve(std::min(total_points, max_points));

  const std::uint8_t * data = msg.data.data();
  for (std::size_t i = 0; i < total_points; i += stride) {
    const std::uint8_t * ptr = data + i * msg.point_step;
    LidarDisplayPoint pt;
    if (!readFieldAsFloat(ptr, msg.point_step, fx->offset, fx->datatype, pt.x) ||
      !readFieldAsFloat(ptr, msg.point_step, fy->offset, fy->datatype, pt.y) ||
      !readFieldAsFloat(ptr, msg.point_step, fz->offset, fz->datatype, pt.z))
    {
      continue;
    }
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    if (std::abs(pt.x) > kMaxCoordAbsM || std::abs(pt.y) > kMaxCoordAbsM ||
      std::abs(pt.z) > kMaxCoordAbsM)
    {
      continue;
    }
    if (fi) {
      float inten = 0.0F;
      if (readFieldAsFloat(ptr, msg.point_step, fi->offset, fi->datatype, inten) &&
        std::isfinite(inten))
      {
        pt.intensity = inten;
      }
    }
    out.push_back(pt);
  }
  return out;
}

LidarPointCloudCanvas::LidarPointCloudCanvas(QWidget * parent)
: QWidget(parent)
{
  setMinimumSize(320, 180);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  setMouseTracking(false);
}

void LidarPointCloudCanvas::setPoints(std::vector<LidarDisplayPoint> points, bool has_intensity)
{
  points_ = std::move(points);
  has_intensity_ = has_intensity;
  update();
}

void LidarPointCloudCanvas::setViewMode(ViewMode mode)
{
  view_mode_ = mode;
  if (mode == ViewMode::TopDown) {
    pitch_rad_ = kPi * 0.5;
    yaw_rad_ = 0.0;
  } else {
    pitch_rad_ = 0.95;
  }
  update();
}

void LidarPointCloudCanvas::setColorMode(ColorMode mode)
{
  color_mode_ = mode;
  update();
}

void LidarPointCloudCanvas::resetView()
{
  yaw_rad_ = 0.0;
  pitch_rad_ = (view_mode_ == ViewMode::TopDown) ? (kPi * 0.5) : 0.95;
  range_m_ = 10.0;
  pan_x_px_ = 0.0;
  pan_y_px_ = 0.0;
  update();
}

QPointF LidarPointCloudCanvas::projectPoint(
  float x, float y, float z,
  double cx, double cy, double scale,
  double cos_yaw, double sin_yaw,
  double cos_pitch, double sin_pitch) const
{
  // Robot frame: +X forward (up on screen at yaw=0), +Y left (left on screen), +Z up.
  const double rx = static_cast<double>(x) * cos_yaw - static_cast<double>(y) * sin_yaw;
  const double ry = static_cast<double>(x) * sin_yaw + static_cast<double>(y) * cos_yaw;
  const double sx = -ry;
  const double sy = -(rx * sin_pitch + static_cast<double>(z) * cos_pitch);
  return QPointF(cx + sx * scale, cy + sy * scale);
}

void LidarPointCloudCanvas::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, false);
  painter.fillRect(rect(), QColor(24, 28, 34));

  const int w = width();
  const int h = height();
  const double cx = w * 0.5 + pan_x_px_;
  const double cy = h * 0.52 + pan_y_px_;
  const double half_dim = std::max(1.0, std::min(w, h) * 0.46);
  const double scale = half_dim / std::max(1.0, range_m_);

  const double cos_yaw = std::cos(yaw_rad_);
  const double sin_yaw = std::sin(yaw_rad_);
  const double cos_pitch = std::cos(pitch_rad_);
  const double sin_pitch = std::sin(pitch_rad_);

  // Draw concentric range rings in z = 0 plane.
  painter.setPen(QPen(QColor(52, 60, 72), 1));
  const double rings[] = {2.0, 5.0, 10.0, 15.0, 20.0, 30.0};
  for (double r : rings) {
    if (r > range_m_ * 1.4) {
      continue;
    }
    constexpr int kSegments = 48;
    QPointF prev = projectPoint(
      static_cast<float>(r), 0.0F, 0.0F,
      cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch);
    for (int s = 1; s <= kSegments; ++s) {
      const double a = (2.0 * kPi * s) / kSegments;
      QPointF curr = projectPoint(
        static_cast<float>(r * std::cos(a)),
        static_cast<float>(r * std::sin(a)),
        0.0F, cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch);
      painter.drawLine(prev, curr);
      prev = curr;
    }
    QPointF label_pos = projectPoint(
      static_cast<float>(r), 0.0F, 0.0F,
      cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch);
    painter.setPen(QColor(115, 128, 145));
    painter.drawText(label_pos + QPointF(4, -2), QString("%1m").arg(static_cast<int>(r)));
    painter.setPen(QPen(QColor(52, 60, 72), 1));
  }

  // Draw LiDAR origin axes (+X forward red, +Y left green).
  const QPointF origin = projectPoint(
    0.0F, 0.0F, 0.0F, cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch);
  const QPointF x_axis = projectPoint(
    1.5F, 0.0F, 0.0F, cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch);
  const QPointF y_axis = projectPoint(
    0.0F, 1.5F, 0.0F, cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch);
  painter.setPen(QPen(QColor(230, 80, 80), 2));
  painter.drawLine(origin, x_axis);
  painter.setPen(QPen(QColor(70, 200, 100), 2));
  painter.drawLine(origin, y_axis);

  // Draw approximate Traymover robot footprint outline around origin.
  const float footprint[][2] = {
    {-0.40F, -0.275F}, {-0.40F, 0.275F}, {0.40F, 0.275F}, {0.40F, 0.11F},
    {0.50F, 0.11F}, {0.50F, -0.11F}, {0.40F, -0.11F}, {0.40F, -0.275F},
  };
  painter.setPen(QPen(QColor(240, 200, 60), 1.5));
  for (std::size_t i = 0; i < 8; ++i) {
    const auto & p0 = footprint[i];
    const auto & p1 = footprint[(i + 1) % 8];
    painter.drawLine(
      projectPoint(p0[0], p0[1], 0.0F, cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch),
      projectPoint(p1[0], p1[1], 0.0F, cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch));
  }

  if (points_.empty()) {
    painter.setPen(QColor(154, 165, 177));
    painter.drawText(rect(), Qt::AlignCenter, "Waiting for LiDAR...");
    return;
  }

  float inten_max = 1.0F;
  if (color_mode_ == ColorMode::Intensity && has_intensity_) {
    for (const auto & pt : points_) {
      inten_max = std::max(inten_max, pt.intensity);
    }
  }

  // Draw live points.
  for (const auto & pt : points_) {
    const QPointF p = projectPoint(
      pt.x, pt.y, pt.z, cx, cy, scale, cos_yaw, sin_yaw, cos_pitch, sin_pitch);
    const int px = static_cast<int>(p.x());
    const int py = static_cast<int>(p.y());
    if (px < 0 || px >= w || py < 0 || py >= h) {
      continue;
    }
    float t = 0.5F;
    if (color_mode_ == ColorMode::Intensity && has_intensity_) {
      t = pt.intensity / inten_max;
    } else {
      t = (pt.z + 0.5F) / 2.5F;
    }
    painter.fillRect(px, py, 2, 2, turboColor(t));
  }
}

void LidarPointCloudCanvas::mousePressEvent(QMouseEvent * event)
{
  last_mouse_pos_ = event->pos();
  drag_button_ = event->button();
  event->accept();
}

void LidarPointCloudCanvas::mouseMoveEvent(QMouseEvent * event)
{
  const QPoint delta = event->pos() - last_mouse_pos_;
  last_mouse_pos_ = event->pos();

  const bool pan =
    (drag_button_ == Qt::RightButton) ||
    (drag_button_ == Qt::MiddleButton) ||
    (event->modifiers() & Qt::ShiftModifier) ||
    (view_mode_ == ViewMode::TopDown);

  if (pan) {
    pan_x_px_ += delta.x();
    pan_y_px_ += delta.y();
  } else if (drag_button_ == Qt::LeftButton) {
    yaw_rad_ += delta.x() * 0.01;
    pitch_rad_ = std::clamp(pitch_rad_ + delta.y() * 0.01, 0.15, kPi * 0.5);
  }
  update();
  event->accept();
}

void LidarPointCloudCanvas::wheelEvent(QWheelEvent * event)
{
  const int delta = event->angleDelta().y();
  if (delta != 0) {
    const double factor = (delta > 0) ? 0.85 : 1.18;
    range_m_ = std::clamp(range_m_ * factor, 2.0, 50.0);
    update();
  }
  event->accept();
}

Option22LidarPanel::Option22LidarPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout;
  layout->setContentsMargins(4, 4, 4, 4);
  layout->setSpacing(4);

  auto * bar = new QHBoxLayout;
  bar->setSpacing(4);

  btn_3d_ = new QPushButton("3D");
  btn_top_ = new QPushButton("Top");
  btn_height_ = new QPushButton("Height");
  btn_intensity_ = new QPushButton("Intensity");
  btn_reset_ = new QPushButton("Reset");

  for (auto * btn : {btn_3d_, btn_top_, btn_height_, btn_intensity_}) {
    btn->setCheckable(true);
    btn->setMaximumHeight(24);
    btn->setStyleSheet(
      "QPushButton:checked { background-color: #1f6feb; color: white; font-weight: bold; }");
  }
  btn_reset_->setMaximumHeight(24);
  btn_3d_->setChecked(true);
  btn_height_->setChecked(true);

  status_label_ = new QLabel(QString::fromStdString("Waiting for " + topic_));
  status_label_->setStyleSheet("QLabel { color: #b8c2cc; font-size: 11px; }");
  status_label_->setVisible(show_status_);

  bar->addWidget(btn_3d_);
  bar->addWidget(btn_top_);
  bar->addSpacing(8);
  bar->addWidget(btn_height_);
  bar->addWidget(btn_intensity_);
  bar->addSpacing(8);
  bar->addWidget(btn_reset_);
  bar->addSpacing(10);
  bar->addWidget(status_label_, 1);
  bar->addStretch(1);

  canvas_ = new LidarPointCloudCanvas(this);
  layout->addLayout(bar);
  layout->addWidget(canvas_, 1);
  setLayout(layout);

  connect(btn_3d_, SIGNAL(clicked()), this, SLOT(onViewMode3D()));
  connect(btn_top_, SIGNAL(clicked()), this, SLOT(onViewModeTop()));
  connect(btn_height_, SIGNAL(clicked()), this, SLOT(onColorModeHeight()));
  connect(btn_intensity_, SIGNAL(clicked()), this, SLOT(onColorModeIntensity()));
  connect(btn_reset_, SIGNAL(clicked()), this, SLOT(onResetView()));

  refresh_timer_ = new QTimer(this);
  connect(refresh_timer_, SIGNAL(timeout()), this, SLOT(refreshDisplay()));
  refresh_timer_->start(kRefreshIntervalMs);
}

void Option22LidarPanel::onInitialize()
{
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    status_label_->setText("RViz ROS node unavailable");
    return;
  }
  node_ = abstraction->get_raw_node();
  subscribeToTopic();
  QTimer::singleShot(50, this, SLOT(applyDockLayout()));
}

void Option22LidarPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString topic_val;
  if (config.mapGetString("Topic", &topic_val) && !topic_val.trimmed().isEmpty()) {
    topic_ = topic_val.trimmed().toStdString();
    if (node_) {
      subscribeToTopic();
    }
  }
  QString dock_val;
  if (config.mapGetString("Dock Area", &dock_val) && !dock_val.trimmed().isEmpty()) {
    dock_area_ = dock_val.trimmed().toLower().toStdString();
  }
  bool show_status_val = show_status_;
  if (config.mapGetBool("Show Status", &show_status_val)) {
    show_status_ = show_status_val;
    if (status_label_) {
      status_label_->setVisible(show_status_);
    }
  }
}

void Option22LidarPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Topic", QString::fromStdString(topic_));
  config.mapSetValue("Dock Area", QString::fromStdString(dock_area_));
  config.mapSetValue("Show Status", show_status_);
}

void Option22LidarPanel::subscribeToTopic()
{
  if (!node_) {
    return;
  }
  cloud_sub_.reset();
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(2)).best_effort().durability_volatile();
  cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    topic_,
    qos,
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      this->onCloudMessage(msg);
    });
  status_label_->setText(QString::fromStdString("Waiting for " + topic_));
}

void Option22LidarPanel::onCloudMessage(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  auto points = extractLidarPoints(*msg);
  bool has_intensity = false;
  for (const auto & field : msg->fields) {
    if (field.name == "intensity" || field.name == "reflectivity") {
      has_intensity = true;
      break;
    }
  }

  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(cloud_mutex_);
  if (received_any_) {
    const double dt = std::chrono::duration<double>(now - last_cloud_time_).count();
    if (dt > 1e-4 && dt < 5.0) {
      const double inst_hz = 1.0 / dt;
      hz_estimate_ = (hz_estimate_ <= 0.0) ? inst_hz : (0.8 * hz_estimate_ + 0.2 * inst_hz);
    }
  }
  last_cloud_time_ = now;
  received_any_ = true;
  raw_point_count_ = static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
  frame_id_ = msg->header.frame_id;
  latest_points_ = std::move(points);
  latest_has_intensity_ = has_intensity;
  has_new_cloud_ = true;
}

void Option22LidarPanel::refreshDisplay()
{
  bool received = false;
  std::size_t raw_count = 0;
  std::size_t shown_count = 0;
  std::string frame;
  double hz = 0.0;
  double age_sec = 0.0;
  std::vector<LidarDisplayPoint> points;
  bool has_intensity = false;
  bool updated = false;

  {
    std::lock_guard<std::mutex> lock(cloud_mutex_);
    received = received_any_;
    raw_count = raw_point_count_;
    frame = frame_id_;
    hz = hz_estimate_;
    if (received) {
      age_sec = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - last_cloud_time_).count();
    }
    if (has_new_cloud_) {
      points = latest_points_;
      has_intensity = latest_has_intensity_;
      has_new_cloud_ = false;
      updated = true;
    }
  }

  if (updated) {
    shown_count = points.size();
    canvas_->setPoints(std::move(points), has_intensity);
  }

  if (!show_status_) {
    return;
  }

  if (!received) {
    status_label_->setText(QString::fromStdString("Waiting for " + topic_));
  } else if (age_sec > kStaleTimeoutSec) {
    status_label_->setText(
      QString("%1 | %2 | stale (%3 s)")
      .arg(QString::fromStdString(topic_))
      .arg(QString::fromStdString(frame))
      .arg(age_sec, 0, 'f', 1));
  } else {
    status_label_->setText(
      QString("%1 | frame=%2 | %3 pts | %4 Hz | range %5 m")
      .arg(QString::fromStdString(topic_))
      .arg(QString::fromStdString(frame))
      .arg(static_cast<qulonglong>(updated ? shown_count : raw_count))
      .arg(hz, 0, 'f', 1)
      .arg(canvas_->rangeMeters(), 0, 'f', 1));
  }
}

void Option22LidarPanel::onViewMode3D()
{
  btn_3d_->setChecked(true);
  btn_top_->setChecked(false);
  canvas_->setViewMode(LidarPointCloudCanvas::ViewMode::Perspective3D);
}

void Option22LidarPanel::onViewModeTop()
{
  btn_3d_->setChecked(false);
  btn_top_->setChecked(true);
  canvas_->setViewMode(LidarPointCloudCanvas::ViewMode::TopDown);
}

void Option22LidarPanel::onColorModeHeight()
{
  btn_height_->setChecked(true);
  btn_intensity_->setChecked(false);
  canvas_->setColorMode(LidarPointCloudCanvas::ColorMode::HeightZ);
}

void Option22LidarPanel::onColorModeIntensity()
{
  btn_height_->setChecked(false);
  btn_intensity_->setChecked(true);
  canvas_->setColorMode(LidarPointCloudCanvas::ColorMode::Intensity);
}

void Option22LidarPanel::onResetView()
{
  canvas_->resetView();
}

void Option22LidarPanel::applyDockLayout()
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
  my_dock->setFloating(false);

  if (dock_area_ == "bottom") {
    main_win->addDockWidget(Qt::BottomDockWidgetArea, my_dock);
    main_win->resizeDocks({my_dock}, {280}, Qt::Vertical);
    return;
  }

  QDockWidget * camera_dock = nullptr;
  for (auto * dock : main_win->findChildren<QDockWidget *>()) {
    if (dock != my_dock && dock->windowTitle().contains("Camera", Qt::CaseInsensitive) &&
      !dock->windowTitle().contains("Map", Qt::CaseInsensitive))
    {
      camera_dock = dock;
      break;
    }
  }

  main_win->addDockWidget(Qt::LeftDockWidgetArea, my_dock);
  if (camera_dock && main_win->dockWidgetArea(camera_dock) == Qt::LeftDockWidgetArea) {
    main_win->splitDockWidget(camera_dock, my_dock, Qt::Vertical);
    main_win->resizeDocks({camera_dock, my_dock}, {520, 520}, Qt::Horizontal);
    main_win->resizeDocks({camera_dock, my_dock}, {420, 420}, Qt::Vertical);
  } else {
    main_win->resizeDocks({my_dock}, {520}, Qt::Horizontal);
  }
}

}  // namespace traymover_robot_safety

PLUGINLIB_EXPORT_CLASS(traymover_robot_safety::Option22LidarPanel, rviz_common::Panel)

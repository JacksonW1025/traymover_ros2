#include "traymover_robot_safety/option22_map_follow_panel.hpp"

#include <OgreQuaternion.h>
#include <OgreVector3.h>

#include <QDockWidget>
#include <QHBoxLayout>
#include <QMainWindow>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"
#include "rviz_common/properties/property.hpp"
#include "rviz_common/properties/vector_property.hpp"
#include "rviz_common/view_controller.hpp"
#include "rviz_common/view_manager.hpp"
#include "rviz_common/window_manager_interface.hpp"

namespace
{
constexpr int kFollowTimerMs = 100;
constexpr char kFixedFrameToken[] = "<Fixed Frame>";
}  // namespace

namespace traymover_robot_safety
{

MapFollowMode resolveMapFollowMode(bool follow_enabled, bool tf_available)
{
  if (!follow_enabled) {
    return MapFollowMode::FreeView;
  }
  return tf_available ? MapFollowMode::FollowingLocked : MapFollowMode::FollowingWaitingTf;
}

QString formatMapFollowStatus(MapFollowMode mode, const QString & target_frame)
{
  switch (mode) {
    case MapFollowMode::FreeView:
      return "Free view (drag/zoom freely for 2D Pose / 2D Goal)";
    case MapFollowMode::FollowingLocked:
      return QString("Following %1 (camera centered on robot; scroll to zoom)").arg(target_frame);
    case MapFollowMode::FollowingWaitingTf:
      return QString("Follow ON - waiting for %1 TF...").arg(target_frame);
  }
  return QString();
}

Option22MapFollowPanel::Option22MapFollowPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QHBoxLayout;
  layout->setContentsMargins(6, 4, 6, 4);
  layout->setSpacing(8);

  follow_button_ = new QPushButton("镜头居中跟随: OFF");
  follow_button_->setCheckable(true);
  follow_button_->setChecked(false);
  follow_button_->setMinimumHeight(30);
  follow_button_->setMinimumWidth(170);
  follow_button_->setStyleSheet(
    "QPushButton { padding: 4px 10px; font-weight: bold; }"
    "QPushButton:checked { background-color: #0b6b2b; color: white; font-weight: bold; }");

  center_button_ = new QPushButton("立即居中");
  center_button_->setMinimumHeight(30);
  center_button_->setMinimumWidth(90);

  status_label_ = new QLabel(
    formatMapFollowStatus(MapFollowMode::FreeView, QString::fromStdString(target_frame_)));
  status_label_->setStyleSheet("QLabel { color: #b8c2cc; font-size: 12px; }");
  status_label_->setVisible(show_status_);

  layout->addWidget(follow_button_);
  layout->addWidget(center_button_);
  layout->addWidget(status_label_, 1);
  layout->addStretch(1);
  setLayout(layout);
  setMaximumHeight(44);

  connect(follow_button_, SIGNAL(toggled(bool)), this, SLOT(onFollowToggled(bool)));
  connect(center_button_, SIGNAL(clicked()), this, SLOT(onCenterNowClicked()));

  follow_timer_ = new QTimer(this);
  connect(follow_timer_, SIGNAL(timeout()), this, SLOT(onTick()));
  follow_timer_->start(kFollowTimerMs);
}

void Option22MapFollowPanel::onInitialize()
{
  updateStatusUi(MapFollowMode::FreeView);
  QTimer::singleShot(20, this, SLOT(applyDockLayout()));
}

void Option22MapFollowPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString frame_val;
  if (config.mapGetString("Target Frame", &frame_val) && !frame_val.trimmed().isEmpty()) {
    target_frame_ = frame_val.trimmed().toStdString();
  }
  bool show_status_val = show_status_;
  if (config.mapGetBool("Show Status", &show_status_val)) {
    show_status_ = show_status_val;
    if (status_label_) {
      status_label_->setVisible(show_status_);
    }
  }
}

void Option22MapFollowPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("Target Frame", QString::fromStdString(target_frame_));
  config.mapSetValue("Show Status", show_status_);
}

bool Option22MapFollowPanel::lookupTargetInFixedFrame(double & x, double & y, double & z) const
{
  auto * ctx = getDisplayContext();
  if (!ctx || !ctx->getFrameManager()) {
    return false;
  }
  Ogre::Vector3 position;
  Ogre::Quaternion orientation;
  if (!ctx->getFrameManager()->getTransform(target_frame_, position, orientation)) {
    return false;
  }
  x = static_cast<double>(position.x);
  y = static_cast<double>(position.y);
  z = static_cast<double>(position.z);
  return true;
}

bool Option22MapFollowPanel::setViewTargetFrame(const QString & frame_name) const
{
  auto * ctx = getDisplayContext();
  if (!ctx || !ctx->getViewManager()) {
    return false;
  }
  auto * view = ctx->getViewManager()->getCurrent();
  if (!view) {
    return false;
  }
  auto * target_prop = view->subProp("Target Frame");
  if (!target_prop) {
    return false;
  }
  if (target_prop->getValue().toString() != frame_name) {
    target_prop->setValue(frame_name);
  }
  return true;
}

bool Option22MapFollowPanel::resetFocalPointToZero() const
{
  auto * ctx = getDisplayContext();
  if (!ctx || !ctx->getViewManager()) {
    return false;
  }
  auto * view = ctx->getViewManager()->getCurrent();
  if (!view) {
    return false;
  }
  auto * focal_prop = qobject_cast<rviz_common::properties::VectorProperty *>(
    view->subProp("Focal Point"));
  if (!focal_prop) {
    return false;
  }
  if (focal_prop->getVector().squaredLength() > 1e-6F) {
    focal_prop->setVector(Ogre::Vector3::ZERO);
    ctx->queueRender();
  }
  return true;
}

void Option22MapFollowPanel::updateStatusUi(MapFollowMode mode)
{
  follow_button_->setText(
    follow_enabled_ ? "镜头居中跟随: ON" : "镜头居中跟随: OFF");
  status_label_->setText(
    formatMapFollowStatus(mode, QString::fromStdString(target_frame_)));
}

void Option22MapFollowPanel::onFollowToggled(bool checked)
{
  follow_enabled_ = checked;
  if (!follow_enabled_) {
    if (locked_to_target_) {
      // Switching back to <Fixed Frame> preserves the current camera world position
      // so the operator can pan/zoom freely and select 2D Goal Pose without jumps.
      setViewTargetFrame(kFixedFrameToken);
      locked_to_target_ = false;
      if (getDisplayContext()) {
        getDisplayContext()->queueRender();
      }
    }
    updateStatusUi(MapFollowMode::FreeView);
    return;
  }

  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  const bool has_tf = lookupTargetInFixedFrame(x, y, z);
  if (has_tf) {
    if (setViewTargetFrame(QString::fromStdString(target_frame_))) {
      resetFocalPointToZero();
      locked_to_target_ = true;
      if (getDisplayContext()) {
        getDisplayContext()->queueRender();
      }
    }
  }
  updateStatusUi(resolveMapFollowMode(follow_enabled_, has_tf));
}

void Option22MapFollowPanel::onCenterNowClicked()
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  if (!lookupTargetInFixedFrame(x, y, z)) {
    status_label_->setText(
      QString("Cannot center yet - %1 TF unavailable").arg(QString::fromStdString(target_frame_)));
    return;
  }
  auto * ctx = getDisplayContext();
  if (!ctx || !ctx->getViewManager()) {
    return;
  }
  auto * view = ctx->getViewManager()->getCurrent();
  if (!view) {
    return;
  }
  if (follow_enabled_ && locked_to_target_) {
    resetFocalPointToZero();
  } else {
    view->lookAt(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
  }
  ctx->queueRender();
}

void Option22MapFollowPanel::onTick()
{
  if (!follow_enabled_) {
    return;
  }
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  const bool has_tf = lookupTargetInFixedFrame(x, y, z);
  if (has_tf) {
    if (setViewTargetFrame(QString::fromStdString(target_frame_))) {
      locked_to_target_ = true;
      resetFocalPointToZero();
    }
  }
  updateStatusUi(resolveMapFollowMode(follow_enabled_, has_tf));
}

void Option22MapFollowPanel::applyDockLayout()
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
  my_dock->setFloating(false);
  if (!show_status_) {
    my_dock->setTitleBarWidget(new QWidget(my_dock));
  }
  main_win->addDockWidget(Qt::TopDockWidgetArea, my_dock);
  main_win->resizeDocks({my_dock}, {40}, Qt::Vertical);
}

}  // namespace traymover_robot_safety

PLUGINLIB_EXPORT_CLASS(traymover_robot_safety::Option22MapFollowPanel, rviz_common::Panel)

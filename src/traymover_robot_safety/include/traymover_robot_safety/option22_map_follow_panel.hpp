#ifndef TRAYMOVER_ROBOT_SAFETY__OPTION22_MAP_FOLLOW_PANEL_HPP_
#define TRAYMOVER_ROBOT_SAFETY__OPTION22_MAP_FOLLOW_PANEL_HPP_

#include <string>

#include <QLabel>
#include <QPushButton>
#include <QString>
#include <QTimer>

#include "rviz_common/config.hpp"
#include "rviz_common/panel.hpp"

namespace traymover_robot_safety
{

enum class MapFollowMode { FreeView, FollowingLocked, FollowingWaitingTf };

/// Pure state helper for formatting UI labels from follow toggle and TF availability.
MapFollowMode resolveMapFollowMode(bool follow_enabled, bool tf_available);
QString formatMapFollowStatus(MapFollowMode mode, const QString & target_frame);

class Option22MapFollowPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit Option22MapFollowPanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onFollowToggled(bool checked);
  void onCenterNowClicked();
  void onTick();
  void applyDockLayout();

private:
  bool lookupTargetInFixedFrame(double & x, double & y, double & z) const;
  bool setViewTargetFrame(const QString & frame_name) const;
  bool resetFocalPointToZero() const;
  void updateStatusUi(MapFollowMode mode);

  QPushButton * follow_button_{nullptr};
  QPushButton * center_button_{nullptr};
  QLabel * status_label_{nullptr};
  QTimer * follow_timer_{nullptr};

  std::string target_frame_{"base_link"};
  bool show_status_{false};
  bool follow_enabled_{false};
  bool locked_to_target_{false};
  bool layout_applied_{false};
};

}  // namespace traymover_robot_safety

#endif  // TRAYMOVER_ROBOT_SAFETY__OPTION22_MAP_FOLLOW_PANEL_HPP_

#ifndef TRAYMOVER_ROBOT_SAFETY__MAP_EDITOR_PANEL_HPP_
#define TRAYMOVER_ROBOT_SAFETY__MAP_EDITOR_PANEL_HPP_

#include <QButtonGroup>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QString>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "std_msgs/msg/string.hpp"

namespace traymover_robot_safety
{

class MapEditorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit MapEditorPanel(QWidget * parent = nullptr);
  ~MapEditorPanel() override = default;

  void onInitialize() override;

private slots:
  void syncFromState();
  void onModeOccupiedClicked();
  void onModeFreeClicked();
  void onModeUnknownClicked();
  void onShapeBrushClicked();
  void onShapeLineClicked();
  void onShapeRectClicked();
  void onRadiusSliderChanged(int value_cm);
  void onRadiusSpinChanged(double value_m);
  void onActivateToolClicked();
  void onUndoClicked();
  void onRedoClicked();
  void onSaveClicked();
  void onRestoreOriginalClicked();
  void applyStatusJson(const QString & json_text);

private:
  void sendActionCommand(const QString & action);

  QPushButton * occupied_btn_{nullptr};
  QPushButton * free_btn_{nullptr};
  QPushButton * unknown_btn_{nullptr};
  QButtonGroup * mode_group_{nullptr};

  QPushButton * brush_btn_{nullptr};
  QPushButton * line_btn_{nullptr};
  QPushButton * rect_btn_{nullptr};
  QButtonGroup * shape_group_{nullptr};

  QSlider * radius_slider_{nullptr};
  QDoubleSpinBox * radius_spin_{nullptr};

  QPushButton * activate_tool_btn_{nullptr};
  QPushButton * undo_btn_{nullptr};
  QPushButton * redo_btn_{nullptr};
  QPushButton * save_btn_{nullptr};
  QPushButton * restore_btn_{nullptr};

  QLabel * map_info_label_{nullptr};
  QLabel * status_label_{nullptr};

  bool has_backup_{false};
  bool dirty_{false};

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
};

}  // namespace traymover_robot_safety

#endif  // TRAYMOVER_ROBOT_SAFETY__MAP_EDITOR_PANEL_HPP_

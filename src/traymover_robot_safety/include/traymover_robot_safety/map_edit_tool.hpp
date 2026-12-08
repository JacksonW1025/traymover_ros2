#ifndef TRAYMOVER_ROBOT_SAFETY__MAP_EDIT_TOOL_HPP_
#define TRAYMOVER_ROBOT_SAFETY__MAP_EDIT_TOOL_HPP_

#include <cstdint>
#include <memory>

#include <OgreVector3.h>
#include <QElapsedTimer>
#include <QJsonObject>
#include <QString>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/tool.hpp"
#include "rviz_rendering/viewport_projection_finder.hpp"
#include "std_msgs/msg/string.hpp"

namespace traymover_robot_safety
{

class MapEditTool : public rviz_common::Tool
{
  Q_OBJECT

public:
  MapEditTool();
  ~MapEditTool() override = default;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;

  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override;
  int processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel * panel) override;

private:
  void ensurePublisher();
  void publishCommand(const QJsonObject & obj);
  void publishClearPreview();
  void publishHoverPreview(const Ogre::Vector3 & pt);
  void publishDragPreview(const Ogre::Vector3 & start_pt, const Ogre::Vector3 & end_pt);
  void cancelActiveDrag();
  void updateToolStatusHint();

  std::shared_ptr<rviz_rendering::ViewportProjectionFinder> projection_finder_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;

  bool dragging_{false};
  bool stroke_active_{false};
  uint64_t stroke_counter_{0};
  QString current_stroke_id_;
  Ogre::Vector3 drag_start_{0.0f, 0.0f, 0.0f};
  Ogre::Vector3 last_brush_pt_{0.0f, 0.0f, 0.0f};
  QElapsedTimer preview_throttle_;
};

}  // namespace traymover_robot_safety

#endif  // TRAYMOVER_ROBOT_SAFETY__MAP_EDIT_TOOL_HPP_

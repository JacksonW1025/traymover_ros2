#include "traymover_robot_safety/map_edit_tool.hpp"

#include <cmath>

#include <QCursor>
#include <QJsonArray>
#include <QJsonDocument>
#include <QKeyEvent>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/render_panel.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_common/view_controller.hpp"
#include "rviz_common/view_manager.hpp"
#include "rviz_common/viewport_mouse_event.hpp"
#include "traymover_robot_safety/map_editor_state.hpp"

namespace
{
constexpr char kEditCmdTopic[] = "/map_editor/edit_cmd";
constexpr qint64 kPreviewThrottleMs = 33;
}  // namespace

namespace traymover_robot_safety
{

MapEditTool::MapEditTool()
{
  shortcut_key_ = 'e';
  access_all_keys_ = true;
}

void MapEditTool::onInitialize()
{
  projection_finder_ = std::make_shared<rviz_rendering::ViewportProjectionFinder>();
  setName("Edit 2D Map");
  setCursor(QCursor(Qt::CrossCursor));
  preview_throttle_.start();
  ensurePublisher();
}

void MapEditTool::ensurePublisher()
{
  if (cmd_pub_ || !context_) {
    return;
  }
  auto abstraction = context_->getRosNodeAbstraction().lock();
  if (!abstraction) {
    return;
  }
  node_ = abstraction->get_raw_node();
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable().durability_volatile();
  cmd_pub_ = node_->create_publisher<std_msgs::msg::String>(kEditCmdTopic, qos);
}

void MapEditTool::publishCommand(const QJsonObject & obj)
{
  ensurePublisher();
  if (!cmd_pub_) {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = QJsonDocument(obj).toJson(QJsonDocument::Compact).toStdString();
  cmd_pub_->publish(msg);
}

void MapEditTool::publishClearPreview()
{
  QJsonObject obj;
  obj["action"] = "preview";
  obj["clear"] = true;
  publishCommand(obj);
}

void MapEditTool::publishHoverPreview(const Ogre::Vector3 & pt)
{
  if (preview_throttle_.elapsed() < kPreviewThrottleMs) {
    return;
  }
  preview_throttle_.restart();
  auto & st = MapEditorState::instance();
  QJsonObject obj;
  obj["action"] = "preview";
  obj["shape"] = "brush";
  obj["mode"] = MapEditorState::modeToCommandString(st.mode());
  obj["radius_m"] = (st.shape() == MapPaintShape::Rect) ? 0.08 : st.radiusMeters();
  obj["point"] = QJsonArray{static_cast<double>(pt.x), static_cast<double>(pt.y)};
  publishCommand(obj);
}

void MapEditTool::publishDragPreview(
  const Ogre::Vector3 & start_pt, const Ogre::Vector3 & end_pt)
{
  if (preview_throttle_.elapsed() < kPreviewThrottleMs) {
    return;
  }
  preview_throttle_.restart();
  auto & st = MapEditorState::instance();
  QJsonObject obj;
  obj["action"] = "preview";
  obj["shape"] = MapEditorState::shapeToCommandString(st.shape());
  obj["mode"] = MapEditorState::modeToCommandString(st.mode());
  obj["radius_m"] = st.radiusMeters();
  obj["start"] = QJsonArray{static_cast<double>(start_pt.x), static_cast<double>(start_pt.y)};
  obj["end"] = QJsonArray{static_cast<double>(end_pt.x), static_cast<double>(end_pt.y)};
  publishCommand(obj);
}

void MapEditTool::cancelActiveDrag()
{
  if (stroke_active_) {
    QJsonObject end_cmd;
    end_cmd["action"] = "stroke_end";
    end_cmd["stroke_id"] = current_stroke_id_;
    publishCommand(end_cmd);
    stroke_active_ = false;
  }
  dragging_ = false;
  publishClearPreview();
}

void MapEditTool::updateToolStatusHint()
{
  auto & st = MapEditorState::instance();
  setStatus(
    QString(
      "Edit 2D Map [%1 | %2 | r=%3m]  左键绘制 | 中键或Shift+左键平移 | 滚轮缩放 | "
      "1/2/3切模式 B/L/R切形状 [/]调粗细 Ctrl+Z撤销 Ctrl+S保存")
    .arg(MapEditorState::modeToCommandString(st.mode()))
    .arg(MapEditorState::shapeToCommandString(st.shape()))
    .arg(st.radiusMeters(), 0, 'f', 2));
}

void MapEditTool::activate()
{
  ensurePublisher();
  updateToolStatusHint();
}

void MapEditTool::deactivate()
{
  cancelActiveDrag();
}

int MapEditTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  // Allow right-click to cancel an in-progress line/rect drag cleanly.
  if (dragging_ && event.rightDown()) {
    cancelActiveDrag();
    return Render;
  }

  // Delegate wheel, middle/right drag, and Shift+left drag directly to the
  // current RViz view controller so users can pan/zoom without switching tools.
  const bool camera_gesture =
    (event.type == QEvent::Wheel) ||
    event.middle() || event.middleDown() || event.middleUp() ||
    event.right() || event.rightDown() || event.rightUp() ||
    (event.shift() && !dragging_);

  if (camera_gesture) {
    if (context_ && context_->getViewManager() && context_->getViewManager()->getCurrent()) {
      context_->getViewManager()->getCurrent()->handleMouseEvent(event);
    }
    return Render;
  }

  if (!event.panel || !projection_finder_) {
    return 0;
  }

  const auto hit = projection_finder_->getViewportPointProjectionOnXYPlane(
    event.panel->getRenderWindow(), event.x, event.y);
  if (!hit.first) {
    return 0;
  }

  const Ogre::Vector3 pt = hit.second;
  auto & st = MapEditorState::instance();
  const QString mode_str = MapEditorState::modeToCommandString(st.mode());
  const double radius_m = st.radiusMeters();

  if (event.leftDown()) {
    dragging_ = true;
    drag_start_ = pt;
    last_brush_pt_ = pt;
    updateToolStatusHint();

    if (st.shape() == MapPaintShape::Brush) {
      ++stroke_counter_;
      current_stroke_id_ = QString("s_%1").arg(static_cast<qulonglong>(stroke_counter_));
      stroke_active_ = true;

      QJsonObject begin_cmd;
      begin_cmd["action"] = "stroke_begin";
      begin_cmd["stroke_id"] = current_stroke_id_;
      begin_cmd["mode"] = mode_str;
      publishCommand(begin_cmd);

      QJsonObject seg_cmd;
      seg_cmd["action"] = "brush_segment";
      seg_cmd["stroke_id"] = current_stroke_id_;
      seg_cmd["mode"] = mode_str;
      seg_cmd["radius_m"] = radius_m;
      seg_cmd["start"] = QJsonArray{static_cast<double>(pt.x), static_cast<double>(pt.y)};
      seg_cmd["end"] = QJsonArray{static_cast<double>(pt.x), static_cast<double>(pt.y)};
      publishCommand(seg_cmd);
    } else {
      publishDragPreview(drag_start_, pt);
    }
    return Render;
  }

  if (event.type == QEvent::MouseMove) {
    if (dragging_ && event.left()) {
      if (st.shape() == MapPaintShape::Brush && stroke_active_) {
        const float dx = pt.x - last_brush_pt_.x;
        const float dy = pt.y - last_brush_pt_.y;
        if ((dx * dx + dy * dy) >= 1e-6f) {
          QJsonObject seg_cmd;
          seg_cmd["action"] = "brush_segment";
          seg_cmd["stroke_id"] = current_stroke_id_;
          seg_cmd["mode"] = mode_str;
          seg_cmd["radius_m"] = radius_m;
          seg_cmd["start"] = QJsonArray{
            static_cast<double>(last_brush_pt_.x), static_cast<double>(last_brush_pt_.y)};
          seg_cmd["end"] = QJsonArray{static_cast<double>(pt.x), static_cast<double>(pt.y)};
          publishCommand(seg_cmd);
          last_brush_pt_ = pt;
        }
        publishHoverPreview(pt);
      } else {
        publishDragPreview(drag_start_, pt);
      }
      return Render;
    }

    if (!dragging_) {
      publishHoverPreview(pt);
    }
    return 0;
  }

  if (event.leftUp() && dragging_) {
    if (st.shape() == MapPaintShape::Brush && stroke_active_) {
      QJsonObject end_cmd;
      end_cmd["action"] = "stroke_end";
      end_cmd["stroke_id"] = current_stroke_id_;
      publishCommand(end_cmd);
      stroke_active_ = false;
    } else if (st.shape() == MapPaintShape::Line) {
      QJsonObject line_cmd;
      line_cmd["action"] = "line";
      line_cmd["mode"] = mode_str;
      line_cmd["radius_m"] = radius_m;
      line_cmd["start"] = QJsonArray{
        static_cast<double>(drag_start_.x), static_cast<double>(drag_start_.y)};
      line_cmd["end"] = QJsonArray{static_cast<double>(pt.x), static_cast<double>(pt.y)};
      publishCommand(line_cmd);
      publishClearPreview();
    } else if (st.shape() == MapPaintShape::Rect) {
      QJsonObject rect_cmd;
      rect_cmd["action"] = "rect";
      rect_cmd["mode"] = mode_str;
      rect_cmd["start"] = QJsonArray{
        static_cast<double>(drag_start_.x), static_cast<double>(drag_start_.y)};
      rect_cmd["end"] = QJsonArray{static_cast<double>(pt.x), static_cast<double>(pt.y)};
      publishCommand(rect_cmd);
      publishClearPreview();
    }
    dragging_ = false;
    return Render;
  }

  return 0;
}

int MapEditTool::processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel * /*panel*/)
{
  if (!event || event->type() != QEvent::KeyPress) {
    return 0;
  }

  auto & st = MapEditorState::instance();
  const auto mods = event->modifiers();
  const int key = event->key();

  if (mods & Qt::ControlModifier) {
    if (key == Qt::Key_Z) {
      QJsonObject cmd;
      cmd["action"] = (mods & Qt::ShiftModifier) ? "redo" : "undo";
      publishCommand(cmd);
      return Render;
    }
    if (key == Qt::Key_Y) {
      QJsonObject cmd;
      cmd["action"] = "redo";
      publishCommand(cmd);
      return Render;
    }
    if (key == Qt::Key_S) {
      QJsonObject cmd;
      cmd["action"] = "save";
      publishCommand(cmd);
      return Render;
    }
    return 0;
  }

  switch (key) {
    case Qt::Key_1:
      st.setMode(MapPaintMode::Occupied);
      updateToolStatusHint();
      return Render;
    case Qt::Key_2:
      st.setMode(MapPaintMode::Free);
      updateToolStatusHint();
      return Render;
    case Qt::Key_3:
      st.setMode(MapPaintMode::Unknown);
      updateToolStatusHint();
      return Render;
    case Qt::Key_B:
      st.setShape(MapPaintShape::Brush);
      updateToolStatusHint();
      return Render;
    case Qt::Key_L:
      st.setShape(MapPaintShape::Line);
      updateToolStatusHint();
      return Render;
    case Qt::Key_R:
      st.setShape(MapPaintShape::Rect);
      updateToolStatusHint();
      return Render;
    case Qt::Key_BracketLeft:
      st.setRadiusMeters(st.radiusMeters() - 0.05);
      updateToolStatusHint();
      return Render;
    case Qt::Key_BracketRight:
      st.setRadiusMeters(st.radiusMeters() + 0.05);
      updateToolStatusHint();
      return Render;
    case Qt::Key_Escape:
      cancelActiveDrag();
      return Render;
    default:
      break;
  }
  return 0;
}

}  // namespace traymover_robot_safety

PLUGINLIB_EXPORT_CLASS(traymover_robot_safety::MapEditTool, rviz_common::Tool)

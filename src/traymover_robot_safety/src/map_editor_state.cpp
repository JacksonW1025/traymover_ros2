#include "traymover_robot_safety/map_editor_state.hpp"

#include <algorithm>
#include <cmath>

namespace traymover_robot_safety
{

MapEditorState & MapEditorState::instance()
{
  static MapEditorState state;
  return state;
}

double MapEditorState::clampRadiusMeters(double radius_m)
{
  if (!std::isfinite(radius_m)) {
    return kDefaultRadiusMeters;
  }
  return std::clamp(radius_m, kMinRadiusMeters, kMaxRadiusMeters);
}

void MapEditorState::setMode(MapPaintMode mode)
{
  if (mode_ == mode) {
    return;
  }
  mode_ = mode;
  emit stateChanged();
}

void MapEditorState::setShape(MapPaintShape shape)
{
  if (shape_ == shape) {
    return;
  }
  shape_ = shape;
  emit stateChanged();
}

void MapEditorState::setRadiusMeters(double radius_m)
{
  const double clamped = clampRadiusMeters(radius_m);
  if (std::abs(radius_m_ - clamped) < 1e-6) {
    return;
  }
  radius_m_ = clamped;
  emit stateChanged();
}

QString MapEditorState::modeToCommandString(MapPaintMode mode)
{
  switch (mode) {
    case MapPaintMode::Occupied:
      return "occupied";
    case MapPaintMode::Free:
      return "free";
    case MapPaintMode::Unknown:
      return "unknown";
  }
  return "occupied";
}

QString MapEditorState::shapeToCommandString(MapPaintShape shape)
{
  switch (shape) {
    case MapPaintShape::Brush:
      return "brush";
    case MapPaintShape::Line:
      return "line";
    case MapPaintShape::Rect:
      return "rect";
  }
  return "brush";
}

}  // namespace traymover_robot_safety

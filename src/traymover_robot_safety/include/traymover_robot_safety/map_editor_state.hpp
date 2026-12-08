#ifndef TRAYMOVER_ROBOT_SAFETY__MAP_EDITOR_STATE_HPP_
#define TRAYMOVER_ROBOT_SAFETY__MAP_EDITOR_STATE_HPP_

#include <QObject>
#include <QString>

namespace traymover_robot_safety
{

enum class MapPaintMode
{
  Occupied,
  Free,
  Unknown
};

enum class MapPaintShape
{
  Brush,
  Line,
  Rect
};

class MapEditorState : public QObject
{
  Q_OBJECT

public:
  static MapEditorState & instance();

  static constexpr double kMinRadiusMeters = 0.05;
  static constexpr double kMaxRadiusMeters = 3.00;
  static constexpr double kDefaultRadiusMeters = 0.25;

  MapPaintMode mode() const {return mode_;}
  MapPaintShape shape() const {return shape_;}
  double radiusMeters() const {return radius_m_;}

  void setMode(MapPaintMode mode);
  void setShape(MapPaintShape shape);
  void setRadiusMeters(double radius_m);

  static double clampRadiusMeters(double radius_m);
  static QString modeToCommandString(MapPaintMode mode);
  static QString shapeToCommandString(MapPaintShape shape);

signals:
  void stateChanged();

private:
  MapEditorState() = default;
  MapPaintMode mode_{MapPaintMode::Occupied};
  MapPaintShape shape_{MapPaintShape::Brush};
  double radius_m_{kDefaultRadiusMeters};
};

}  // namespace traymover_robot_safety

#endif  // TRAYMOVER_ROBOT_SAFETY__MAP_EDITOR_STATE_HPP_

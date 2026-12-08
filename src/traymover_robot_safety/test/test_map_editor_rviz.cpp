#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "traymover_robot_safety/map_editor_state.hpp"

namespace safety = traymover_robot_safety;

TEST(MapEditorState, ClampsRadiusAndMapsEnumsToCommands)
{
  EXPECT_DOUBLE_EQ(
    safety::MapEditorState::clampRadiusMeters(-1.0),
    safety::MapEditorState::kMinRadiusMeters);
  EXPECT_DOUBLE_EQ(
    safety::MapEditorState::clampRadiusMeters(10.0),
    safety::MapEditorState::kMaxRadiusMeters);
  EXPECT_DOUBLE_EQ(
    safety::MapEditorState::clampRadiusMeters(std::numeric_limits<double>::quiet_NaN()),
    safety::MapEditorState::kDefaultRadiusMeters);
  EXPECT_DOUBLE_EQ(safety::MapEditorState::clampRadiusMeters(0.45), 0.45);

  EXPECT_EQ(
    safety::MapEditorState::modeToCommandString(safety::MapPaintMode::Occupied),
    QString("occupied"));
  EXPECT_EQ(
    safety::MapEditorState::modeToCommandString(safety::MapPaintMode::Free),
    QString("free"));
  EXPECT_EQ(
    safety::MapEditorState::modeToCommandString(safety::MapPaintMode::Unknown),
    QString("unknown"));

  EXPECT_EQ(
    safety::MapEditorState::shapeToCommandString(safety::MapPaintShape::Brush),
    QString("brush"));
  EXPECT_EQ(
    safety::MapEditorState::shapeToCommandString(safety::MapPaintShape::Line),
    QString("line"));
  EXPECT_EQ(
    safety::MapEditorState::shapeToCommandString(safety::MapPaintShape::Rect),
    QString("rect"));
}

TEST(MapEditorState, SingletonUpdatesAndEmitsOnChange)
{
  auto & state = safety::MapEditorState::instance();
  int signal_count = 0;
  QObject::connect(&state, &safety::MapEditorState::stateChanged, [&signal_count]() {
    ++signal_count;
  });

  state.setMode(safety::MapPaintMode::Occupied);
  state.setShape(safety::MapPaintShape::Brush);
  state.setRadiusMeters(0.25);
  signal_count = 0;

  // Setting same value should not emit.
  state.setMode(safety::MapPaintMode::Occupied);
  EXPECT_EQ(signal_count, 0);

  state.setMode(safety::MapPaintMode::Free);
  EXPECT_EQ(state.mode(), safety::MapPaintMode::Free);
  EXPECT_EQ(signal_count, 1);

  state.setShape(safety::MapPaintShape::Rect);
  EXPECT_EQ(state.shape(), safety::MapPaintShape::Rect);
  EXPECT_EQ(signal_count, 2);

  state.setRadiusMeters(0.75);
  EXPECT_DOUBLE_EQ(state.radiusMeters(), 0.75);
  EXPECT_EQ(signal_count, 3);
}

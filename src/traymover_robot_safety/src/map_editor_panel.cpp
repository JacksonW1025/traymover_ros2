#include "traymover_robot_safety/map_editor_panel.hpp"

#include <cmath>

#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMessageBox>
#include <QMetaObject>
#include <QSignalBlocker>
#include <QTimer>
#include <QVBoxLayout>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_common/tool.hpp"
#include "rviz_common/tool_manager.hpp"
#include "traymover_robot_safety/map_editor_state.hpp"

namespace
{
constexpr char kEditCmdTopic[] = "/map_editor/edit_cmd";
constexpr char kStatusTopic[] = "/map_editor/status";
constexpr char kMapEditToolClass[] = "traymover_robot_safety/MapEditTool";
}  // namespace

namespace traymover_robot_safety
{

MapEditorPanel::MapEditorPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * root = new QVBoxLayout;
  root->setContentsMargins(8, 8, 8, 8);
  root->setSpacing(8);

  // --- Mode group ---
  auto * mode_box = new QGroupBox("绘制模式 (Paint Mode)");
  auto * mode_layout = new QVBoxLayout;
  mode_layout->setSpacing(4);

  occupied_btn_ = new QPushButton("[1] 增加黑色障碍 (Add Obstacle)");
  free_btn_ = new QPushButton("[2] 删除障碍变白 (Erase -> Free)");
  unknown_btn_ = new QPushButton("[3] 设为灰色未知 (Set Unknown)");
  for (auto * btn : {occupied_btn_, free_btn_, unknown_btn_}) {
    btn->setCheckable(true);
    btn->setMinimumHeight(32);
  }
  occupied_btn_->setStyleSheet(
    "QPushButton:checked { background-color: #b00020; color: white; font-weight: bold; }");
  free_btn_->setStyleSheet(
    "QPushButton:checked { background-color: #0b6b2b; color: white; font-weight: bold; }");
  unknown_btn_->setStyleSheet(
    "QPushButton:checked { background-color: #546e7a; color: white; font-weight: bold; }");

  mode_group_ = new QButtonGroup(this);
  mode_group_->setExclusive(true);
  mode_group_->addButton(occupied_btn_);
  mode_group_->addButton(free_btn_);
  mode_group_->addButton(unknown_btn_);

  mode_layout->addWidget(occupied_btn_);
  mode_layout->addWidget(free_btn_);
  mode_layout->addWidget(unknown_btn_);
  mode_box->setLayout(mode_layout);
  root->addWidget(mode_box);

  // --- Shape group ---
  auto * shape_box = new QGroupBox("绘制形状 (Shape)");
  auto * shape_layout = new QHBoxLayout;
  shape_layout->setSpacing(4);

  brush_btn_ = new QPushButton("[B] 画笔");
  line_btn_ = new QPushButton("[L] 直线");
  rect_btn_ = new QPushButton("[R] 矩形");
  for (auto * btn : {brush_btn_, line_btn_, rect_btn_}) {
    btn->setCheckable(true);
    btn->setMinimumHeight(30);
    btn->setStyleSheet(
      "QPushButton:checked { background-color: #1565c0; color: white; font-weight: bold; }");
  }

  shape_group_ = new QButtonGroup(this);
  shape_group_->setExclusive(true);
  shape_group_->addButton(brush_btn_);
  shape_group_->addButton(line_btn_);
  shape_group_->addButton(rect_btn_);

  shape_layout->addWidget(brush_btn_);
  shape_layout->addWidget(line_btn_);
  shape_layout->addWidget(rect_btn_);
  shape_box->setLayout(shape_layout);
  root->addWidget(shape_box);

  // --- Radius / line width group ---
  auto * size_box = new QGroupBox("画笔半径 / 线半宽 (Radius m) [ / ]");
  auto * size_layout = new QVBoxLayout;
  auto * slider_row = new QHBoxLayout;

  radius_slider_ = new QSlider(Qt::Horizontal);
  radius_slider_->setRange(5, 300);  // 0.05 m to 3.00 m in cm
  radius_slider_->setSingleStep(5);

  radius_spin_ = new QDoubleSpinBox;
  radius_spin_->setRange(MapEditorState::kMinRadiusMeters, MapEditorState::kMaxRadiusMeters);
  radius_spin_->setSingleStep(0.05);
  radius_spin_->setDecimals(2);
  radius_spin_->setSuffix(" m");
  radius_spin_->setMinimumWidth(82);

  slider_row->addWidget(radius_slider_, 1);
  slider_row->addWidget(radius_spin_);
  size_layout->addLayout(slider_row);

  auto * preset_row = new QHBoxLayout;
  for (double preset : {0.10, 0.25, 0.50, 1.00}) {
    auto * pbtn = new QPushButton(QString("%1m").arg(preset, 0, 'f', preset < 0.5 ? 2 : 1));
    pbtn->setMaximumHeight(26);
    connect(pbtn, &QPushButton::clicked, [preset]() {
      MapEditorState::instance().setRadiusMeters(preset);
    });
    preset_row->addWidget(pbtn);
  }
  size_layout->addLayout(preset_row);
  size_box->setLayout(size_layout);
  root->addWidget(size_box);

  // --- Activate edit tool button ---
  activate_tool_btn_ = new QPushButton("激活地图编辑工具 (快捷键 E)");
  activate_tool_btn_->setMinimumHeight(32);
  activate_tool_btn_->setStyleSheet(
    "QPushButton { background-color: #263238; color: white; font-weight: bold; }");
  root->addWidget(activate_tool_btn_);

  // --- Edit actions ---
  auto * action_box = new QGroupBox("编辑操作 (Actions)");
  auto * action_layout = new QVBoxLayout;
  action_layout->setSpacing(6);

  auto * undo_row = new QHBoxLayout;
  undo_btn_ = new QPushButton("撤销 Undo (0)");
  redo_btn_ = new QPushButton("重做 Redo (0)");
  undo_btn_->setMinimumHeight(30);
  redo_btn_->setMinimumHeight(30);
  undo_btn_->setEnabled(false);
  redo_btn_->setEnabled(false);
  undo_row->addWidget(undo_btn_);
  undo_row->addWidget(redo_btn_);
  action_layout->addLayout(undo_row);

  save_btn_ = new QPushButton("保存覆盖 2D 缓存 (Ctrl+S)");
  save_btn_->setMinimumHeight(36);
  save_btn_->setStyleSheet(
    "QPushButton { background-color: #1b5e20; color: white; font-weight: bold; }");
  action_layout->addWidget(save_btn_);

  restore_btn_ = new QPushButton("恢复原始自动生成地图 (Restore Orig)");
  restore_btn_->setMinimumHeight(28);
  restore_btn_->setEnabled(false);
  action_layout->addWidget(restore_btn_);

  action_box->setLayout(action_layout);
  root->addWidget(action_box);

  // --- Map info & status ---
  map_info_label_ = new QLabel("等待连接 /map_editor/status ...");
  map_info_label_->setWordWrap(true);
  map_info_label_->setStyleSheet("QLabel { font-size: 12px; }");
  root->addWidget(map_info_label_);

  status_label_ = new QLabel(
    "提示: 左键绘制 | 中键或Shift+左键平移 | 滚轮缩放 | 右键取消当前直线/矩形");
  status_label_->setWordWrap(true);
  status_label_->setStyleSheet("QLabel { color: #90a4ae; font-size: 11px; }");
  root->addWidget(status_label_);

  root->addStretch(1);
  setLayout(root);

  connect(occupied_btn_, SIGNAL(clicked()), this, SLOT(onModeOccupiedClicked()));
  connect(free_btn_, SIGNAL(clicked()), this, SLOT(onModeFreeClicked()));
  connect(unknown_btn_, SIGNAL(clicked()), this, SLOT(onModeUnknownClicked()));

  connect(brush_btn_, SIGNAL(clicked()), this, SLOT(onShapeBrushClicked()));
  connect(line_btn_, SIGNAL(clicked()), this, SLOT(onShapeLineClicked()));
  connect(rect_btn_, SIGNAL(clicked()), this, SLOT(onShapeRectClicked()));

  connect(radius_slider_, SIGNAL(valueChanged(int)), this, SLOT(onRadiusSliderChanged(int)));
  connect(radius_spin_, SIGNAL(valueChanged(double)), this, SLOT(onRadiusSpinChanged(double)));

  connect(activate_tool_btn_, SIGNAL(clicked()), this, SLOT(onActivateToolClicked()));
  connect(undo_btn_, SIGNAL(clicked()), this, SLOT(onUndoClicked()));
  connect(redo_btn_, SIGNAL(clicked()), this, SLOT(onRedoClicked()));
  connect(save_btn_, SIGNAL(clicked()), this, SLOT(onSaveClicked()));
  connect(restore_btn_, SIGNAL(clicked()), this, SLOT(onRestoreOriginalClicked()));

  connect(&MapEditorState::instance(), SIGNAL(stateChanged()), this, SLOT(syncFromState()));
  syncFromState();
}

void MapEditorPanel::onInitialize()
{
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    status_label_->setText("RViz ROS node unavailable");
    return;
  }

  node_ = abstraction->get_raw_node();
  const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable().durability_volatile();
  cmd_pub_ = node_->create_publisher<std_msgs::msg::String>(kEditCmdTopic, cmd_qos);

  const auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    kStatusTopic,
    status_qos,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      const QString text = QString::fromStdString(msg->data);
      QMetaObject::invokeMethod(
        this, "applyStatusJson", Qt::QueuedConnection, Q_ARG(QString, text));
    });

  sendActionCommand("request_status");
  QTimer::singleShot(150, this, SLOT(onActivateToolClicked()));
}

void MapEditorPanel::syncFromState()
{
  auto & st = MapEditorState::instance();
  {
    QSignalBlocker b1(occupied_btn_);
    QSignalBlocker b2(free_btn_);
    QSignalBlocker b3(unknown_btn_);
    occupied_btn_->setChecked(st.mode() == MapPaintMode::Occupied);
    free_btn_->setChecked(st.mode() == MapPaintMode::Free);
    unknown_btn_->setChecked(st.mode() == MapPaintMode::Unknown);
  }
  {
    QSignalBlocker b1(brush_btn_);
    QSignalBlocker b2(line_btn_);
    QSignalBlocker b3(rect_btn_);
    brush_btn_->setChecked(st.shape() == MapPaintShape::Brush);
    line_btn_->setChecked(st.shape() == MapPaintShape::Line);
    rect_btn_->setChecked(st.shape() == MapPaintShape::Rect);
  }
  {
    QSignalBlocker b1(radius_slider_);
    QSignalBlocker b2(radius_spin_);
    radius_slider_->setValue(static_cast<int>(std::lround(st.radiusMeters() * 100.0)));
    radius_spin_->setValue(st.radiusMeters());
  }
}

void MapEditorPanel::onModeOccupiedClicked()
{
  MapEditorState::instance().setMode(MapPaintMode::Occupied);
}

void MapEditorPanel::onModeFreeClicked()
{
  MapEditorState::instance().setMode(MapPaintMode::Free);
}

void MapEditorPanel::onModeUnknownClicked()
{
  MapEditorState::instance().setMode(MapPaintMode::Unknown);
}

void MapEditorPanel::onShapeBrushClicked()
{
  MapEditorState::instance().setShape(MapPaintShape::Brush);
}

void MapEditorPanel::onShapeLineClicked()
{
  MapEditorState::instance().setShape(MapPaintShape::Line);
}

void MapEditorPanel::onShapeRectClicked()
{
  MapEditorState::instance().setShape(MapPaintShape::Rect);
}

void MapEditorPanel::onRadiusSliderChanged(int value_cm)
{
  MapEditorState::instance().setRadiusMeters(static_cast<double>(value_cm) / 100.0);
}

void MapEditorPanel::onRadiusSpinChanged(double value_m)
{
  MapEditorState::instance().setRadiusMeters(value_m);
}

void MapEditorPanel::onActivateToolClicked()
{
  if (!getDisplayContext() || !getDisplayContext()->getToolManager()) {
    return;
  }
  auto * tm = getDisplayContext()->getToolManager();
  for (int i = 0; i < tm->numTools(); ++i) {
    auto * tool = tm->getTool(i);
    if (tool && tool->getClassId() == kMapEditToolClass) {
      tm->setCurrentTool(tool);
      return;
    }
  }
  status_label_->setText("未找到 MapEditTool，请在 RViz 工具栏添加 Edit 2D Map");
}

void MapEditorPanel::sendActionCommand(const QString & action)
{
  if (!cmd_pub_) {
    return;
  }
  QJsonObject obj;
  obj["action"] = action;
  std_msgs::msg::String msg;
  msg.data = QJsonDocument(obj).toJson(QJsonDocument::Compact).toStdString();
  cmd_pub_->publish(msg);
}

void MapEditorPanel::onUndoClicked()
{
  sendActionCommand("undo");
}

void MapEditorPanel::onRedoClicked()
{
  sendActionCommand("redo");
}

void MapEditorPanel::onSaveClicked()
{
  sendActionCommand("save");
}

void MapEditorPanel::onRestoreOriginalClicked()
{
  if (!has_backup_) {
    return;
  }
  const auto reply = QMessageBox::question(
    this,
    "恢复原始地图",
    "确定要恢复到首次手动编辑前自动生成的原始 2D 地图吗？\n(恢复后需点击“保存”才会写回缓存文件，也可撤销)",
    QMessageBox::Yes | QMessageBox::No,
    QMessageBox::No);
  if (reply == QMessageBox::Yes) {
    sendActionCommand("restore_original");
  }
}

void MapEditorPanel::applyStatusJson(const QString & json_text)
{
  const auto doc = QJsonDocument::fromJson(json_text.toUtf8());
  if (!doc.isObject()) {
    return;
  }
  const auto obj = doc.object();
  const QString map_name = obj.value("map_name").toString("unknown");
  const int width = obj.value("width").toInt(0);
  const int height = obj.value("height").toInt(0);
  const double res = obj.value("resolution").toDouble(0.05);
  const int occ_cells = obj.value("occupied_cells").toInt(0);
  const int undo_count = obj.value("undo_count").toInt(0);
  const int redo_count = obj.value("redo_count").toInt(0);
  dirty_ = obj.value("dirty").toBool(false);
  has_backup_ = obj.value("has_backup").toBool(false);
  const QString last_msg = obj.value("last_message").toString();

  undo_btn_->setText(QString("撤销 Undo (%1)").arg(undo_count));
  redo_btn_->setText(QString("重做 Redo (%1)").arg(redo_count));
  undo_btn_->setEnabled(undo_count > 0);
  redo_btn_->setEnabled(redo_count > 0);
  restore_btn_->setEnabled(has_backup_);

  if (dirty_) {
    save_btn_->setText("保存覆盖 2D 缓存 * (未保存)");
    save_btn_->setStyleSheet(
      "QPushButton { background-color: #e65100; color: white; font-weight: bold; }");
  } else {
    save_btn_->setText("保存覆盖 2D 缓存 (Ctrl+S)");
    save_btn_->setStyleSheet(
      "QPushButton { background-color: #1b5e20; color: white; font-weight: bold; }");
  }

  map_info_label_->setText(
    QString("地图: %1%2\n尺寸: %3 x %4 (%5 m/px) | 黑色障碍格: %6")
    .arg(map_name)
    .arg(dirty_ ? " [未保存]" : " [已保存]")
    .arg(width)
    .arg(height)
    .arg(res, 0, 'f', 2)
    .arg(occ_cells));

  if (!last_msg.isEmpty()) {
    status_label_->setText(last_msg);
  }
}

}  // namespace traymover_robot_safety

PLUGINLIB_EXPORT_CLASS(traymover_robot_safety::MapEditorPanel, rviz_common::Panel)

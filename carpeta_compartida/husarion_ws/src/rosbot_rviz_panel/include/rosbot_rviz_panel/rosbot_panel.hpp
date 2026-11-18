#ifndef ROSBOT_RVIZ_PANEL__ROSBOT_PANEL_HPP_
#define ROSBOT_RVIZ_PANEL__ROSBOT_PANEL_HPP_

#include <QLabel>
#include <QTabWidget>
#include <QVBoxLayout>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

#include "rosbot_rviz_panel/battery_chassis_widget.hpp"
#include "rosbot_rviz_panel/control_safety_widget.hpp"
#include "rosbot_rviz_panel/diagnostics_dwb_widget.hpp"
#include "rosbot_rviz_panel/slam_map_widget.hpp"

namespace rosbot_rviz_panel
{

class RosbotPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit RosbotPanel(QWidget * parent = nullptr);
  ~RosbotPanel() override = default;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private:
  rclcpp::Node::SharedPtr node_;

  QVBoxLayout * main_layout_{nullptr};
  ControlSafetyWidget * control_safety_widget_{nullptr};
  BatteryChassisWidget * battery_chassis_widget_{nullptr};
  SlamMapWidget * slam_map_widget_{nullptr};
  DiagnosticsDwbWidget * diagnostics_dwb_widget_{nullptr};
  QTabWidget * tab_widget_{nullptr};
  QLabel * status_label_{nullptr};
};

}  // namespace rosbot_rviz_panel

#endif  // ROSBOT_RVIZ_PANEL__ROSBOT_PANEL_HPP_

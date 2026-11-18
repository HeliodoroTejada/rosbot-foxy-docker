#include "rosbot_rviz_panel/rosbot_panel.hpp"

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace rosbot_rviz_panel
{

RosbotPanel::RosbotPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  main_layout_ = new QVBoxLayout(this);
  main_layout_->setContentsMargins(8, 8, 8, 8);
  main_layout_->setSpacing(8);

  // 1. Panel 1 (Zona superior fija): E-Stop + Limitador de Velocidad + Watchdogs
  control_safety_widget_ = new ControlSafetyWidget(this);
  main_layout_->addWidget(control_safety_widget_);

  // 2. Contenedor central de pestanas
  tab_widget_ = new QTabWidget(this);

  // Pestana 1 -> Panel 2: Salud de Bateria y Base
  battery_chassis_widget_ = new BatteryChassisWidget(tab_widget_);
  tab_widget_->addTab(battery_chassis_widget_, "Bateria y Base");

  // Pestana 2 -> Panel 3: SLAM y Minimapa Tactico 2D
  slam_map_widget_ = new SlamMapWidget(tab_widget_);
  tab_widget_->addTab(slam_map_widget_, "SLAM y Mapa");

  // Pestana 3 -> Panel 4: Monitor de Latencias y DWB
  diagnostics_dwb_widget_ = new DiagnosticsDwbWidget(tab_widget_);
  tab_widget_->addTab(diagnostics_dwb_widget_, "Diagnostico y DWB");

  main_layout_->addWidget(tab_widget_);

  // 3. Barra inferior de estado ROS
  status_label_ = new QLabel("Estado ROS: esperando inicializacion...", this);
  status_label_->setStyleSheet("color: #666666; font-size: 11px;");
  main_layout_->addWidget(status_label_);

  setLayout(main_layout_);
}

void RosbotPanel::onInitialize()
{
  rviz_common::Panel::onInitialize();

  auto context = getDisplayContext();
  if (!context) {
    status_label_->setText("Error: DisplayContext no disponible.");
    return;
  }

  auto node_abstraction = context->getRosNodeAbstraction().lock();
  if (!node_abstraction) {
    status_label_->setText("Error: RosNodeAbstraction no disponible.");
    return;
  }

  node_ = node_abstraction->get_raw_node();

  // Inicializar los 4 submodulos conectados al nodo de RViz
  control_safety_widget_->initialize(node_);
  battery_chassis_widget_->initialize(node_);
  slam_map_widget_->initialize(node_);
  diagnostics_dwb_widget_->initialize(node_);

  bool sim_time = false;
  if (node_->has_parameter("use_sim_time")) {
    sim_time = node_->get_parameter("use_sim_time").as_bool();
  }

  status_label_->setText(
    QString("Conectado a nodo: %1 | Reloj: %2")
      .arg(QString::fromStdString(node_->get_name()))
      .arg(sim_time ? "Simulado (Gazebo)" : "Real (Hardware)"));
  status_label_->setStyleSheet("color: #2e7d32; font-weight: bold; font-size: 11px;");
}

void RosbotPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
}

void RosbotPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
}

}  // namespace rosbot_rviz_panel

PLUGINLIB_EXPORT_CLASS(rosbot_rviz_panel::RosbotPanel, rviz_common::Panel)

#include "rosbot_rviz_panel/control_safety_widget.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <QHBoxLayout>
#include <QMetaObject>
#include <QSignalBlocker>
#include <QVBoxLayout>

namespace rosbot_rviz_panel
{

namespace
{
constexpr double kOdomTimeoutSec = 1.0;
constexpr double kParamResponseTimeoutSec = 2.0;

constexpr double kMinLinVel = 0.10;
constexpr double kNormalLinVel = 0.26;
constexpr double kMaxLinVel = 0.80;

constexpr double kMinAngVel = 0.30;
constexpr double kNormalAngVel = 1.00;
constexpr double kMaxAngVel = 2.00;
}  // namespace

ControlSafetyWidget::ControlSafetyWidget(QWidget * parent)
: QWidget(parent)
{
  setupUi();

  estop_pub_timer_ = new QTimer(this);
  estop_pub_timer_->setInterval(50);  // 20 Hz de bloqueo activo en /cmd_vel
  connect(estop_pub_timer_, &QTimer::timeout, this, &ControlSafetyWidget::onEstopTimerTick);

  watchdog_timer_ = new QTimer(this);
  watchdog_timer_->setInterval(250);  // Supervision cada 250 ms
  connect(watchdog_timer_, &QTimer::timeout, this, &ControlSafetyWidget::onWatchdogTimerTick);

  param_debounce_timer_ = new QTimer(this);
  param_debounce_timer_->setSingleShot(true);
  param_debounce_timer_->setInterval(150);
  connect(param_debounce_timer_, &QTimer::timeout, this, &ControlSafetyWidget::sendVelocityParameters);

  // Arranca en estado seguro (No Data) hasta recibir conexion ROS
  applyOdomAvailableStyle(false);
  applyControllerAvailableStyle(false, "No Data (/controller_server)");
}

void ControlSafetyWidget::setupUi()
{
  auto * root_layout = new QVBoxLayout(this);
  root_layout->setContentsMargins(0, 0, 0, 0);
  root_layout->setSpacing(6);

  // 1. Boton E-STOP de enclavamiento
  estop_button_ = new QPushButton("SISTEMA OPERATIVO  |  PULSAR PARA E-STOP", this);
  estop_button_->setCheckable(true);
  estop_button_->setMinimumHeight(44);
  estop_button_->setCursor(Qt::PointingHandCursor);
  estop_button_->setStyleSheet(
    "QPushButton {"
    "  background-color: #2e7d32;"
    "  color: #ffffff;"
    "  font-weight: bold;"
    "  font-size: 12px;"
    "  border: 2px solid #1b5e20;"
    "  border-radius: 5px;"
    "  padding: 6px;"
    "}"
    "QPushButton:hover { background-color: #388e3c; }"
    "QPushButton:checked {"
    "  background-color: #c62828;"
    "  border: 2px solid #7f0000;"
    "  color: #ffffff;"
    "}"
    "QPushButton:checked:hover { background-color: #d32f2f; }");
  connect(estop_button_, &QPushButton::toggled, this, &ControlSafetyWidget::onEstopToggled);
  root_layout->addWidget(estop_button_);

  // 2. Telemetria rapida de velocidad real (/odom) con Watchdog
  odom_vel_label_ = new QLabel("Odometria: No Data (/odom)", this);
  odom_vel_label_->setAlignment(Qt::AlignCenter);
  root_layout->addWidget(odom_vel_label_);

  // 3. Bloque Limitador de Velocidad (Nav2 / DWB)
  speed_group_ = new QGroupBox("Limitador de Velocidad (Nav2 DWB)", this);
  auto * group_layout = new QVBoxLayout(speed_group_);
  group_layout->setContentsMargins(8, 8, 8, 8);
  group_layout->setSpacing(6);

  controller_status_label_ = new QLabel("No Data (/controller_server)", speed_group_);
  controller_status_label_->setAlignment(Qt::AlignRight);
  group_layout->addWidget(controller_status_label_);

  // --- Velocidad Lineal ---
  auto * lin_row = new QHBoxLayout();
  auto * lin_title = new QLabel("V. Lineal:", speed_group_);
  lin_title->setMinimumWidth(62);
  linear_slider_ = new QSlider(Qt::Horizontal, speed_group_);
  linear_slider_->setRange(static_cast<int>(kMinLinVel * 100), static_cast<int>(kMaxLinVel * 100));
  linear_slider_->setValue(static_cast<int>(std::round(kNormalLinVel * 100.0)));

  linear_spin_ = new QDoubleSpinBox(speed_group_);
  linear_spin_->setRange(kMinLinVel, kMaxLinVel);
  linear_spin_->setSingleStep(0.05);
  linear_spin_->setDecimals(2);
  linear_spin_->setSuffix(" m/s");
  linear_spin_->setValue(kNormalLinVel);

  lin_row->addWidget(lin_title);
  lin_row->addWidget(linear_slider_);
  lin_row->addWidget(linear_spin_);
  group_layout->addLayout(lin_row);

  auto * lin_preset_row = new QHBoxLayout();
  btn_lin_slow_ = new QPushButton("Lento (0.15)", speed_group_);
  btn_lin_normal_ = new QPushButton("Normal (0.26)", speed_group_);
  btn_lin_max_ = new QPushButton("Maximo (0.50)", speed_group_);
  lin_preset_row->addWidget(btn_lin_slow_);
  lin_preset_row->addWidget(btn_lin_normal_);
  lin_preset_row->addWidget(btn_lin_max_);
  group_layout->addLayout(lin_preset_row);

  // --- Velocidad Angular ---
  auto * ang_row = new QHBoxLayout();
  auto * ang_title = new QLabel("V. Angular:", speed_group_);
  ang_title->setMinimumWidth(62);
  angular_slider_ = new QSlider(Qt::Horizontal, speed_group_);
  angular_slider_->setRange(static_cast<int>(kMinAngVel * 100), static_cast<int>(kMaxAngVel * 100));
  angular_slider_->setValue(static_cast<int>(std::round(kNormalAngVel * 100.0)));

  angular_spin_ = new QDoubleSpinBox(speed_group_);
  angular_spin_->setRange(kMinAngVel, kMaxAngVel);
  angular_spin_->setSingleStep(0.10);
  angular_spin_->setDecimals(2);
  angular_spin_->setSuffix(" rad/s");
  angular_spin_->setValue(kNormalAngVel);

  ang_row->addWidget(ang_title);
  ang_row->addWidget(angular_slider_);
  ang_row->addWidget(angular_spin_);
  group_layout->addLayout(ang_row);

  auto * ang_preset_row = new QHBoxLayout();
  btn_ang_slow_ = new QPushButton("Lento (0.50)", speed_group_);
  btn_ang_normal_ = new QPushButton("Normal (1.00)", speed_group_);
  btn_ang_max_ = new QPushButton("Maximo (1.80)", speed_group_);
  ang_preset_row->addWidget(btn_ang_slow_);
  ang_preset_row->addWidget(btn_ang_normal_);
  ang_preset_row->addWidget(btn_ang_max_);
  group_layout->addLayout(ang_preset_row);

  connect(linear_slider_, &QSlider::valueChanged, this, &ControlSafetyWidget::onLinearSliderChanged);
  connect(
    linear_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
    this, &ControlSafetyWidget::onLinearSpinChanged);

  connect(angular_slider_, &QSlider::valueChanged, this, &ControlSafetyWidget::onAngularSliderChanged);
  connect(
    angular_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
    this, &ControlSafetyWidget::onAngularSpinChanged);

  connect(btn_lin_slow_, &QPushButton::clicked, this, &ControlSafetyWidget::applyLinearSlow);
  connect(btn_lin_normal_, &QPushButton::clicked, this, &ControlSafetyWidget::applyLinearNormal);
  connect(btn_lin_max_, &QPushButton::clicked, this, &ControlSafetyWidget::applyLinearMax);

  connect(btn_ang_slow_, &QPushButton::clicked, this, &ControlSafetyWidget::applyAngularSlow);
  connect(btn_ang_normal_, &QPushButton::clicked, this, &ControlSafetyWidget::applyAngularNormal);
  connect(btn_ang_max_, &QPushButton::clicked, this, &ControlSafetyWidget::applyAngularMax);

  root_layout->addWidget(speed_group_);
  setLayout(root_layout);
}

void ControlSafetyWidget::initialize(const rclcpp::Node::SharedPtr & node)
{
  node_ = node;
  if (!node_) {
    return;
  }

  cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  cancel_goal_client_ = node_->create_client<action_msgs::srv::CancelGoal>(
    "/navigate_to_pose/_action/cancel_goal");

  controller_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
    node_, "/controller_server");

  auto odom_qos = rclcpp::SensorDataQoS();
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", odom_qos,
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      odom_received_once_ = true;
      last_odom_rx_ = std::chrono::steady_clock::now();
      current_lin_vel_ = msg->twist.twist.linear.x;
      current_ang_vel_ = msg->twist.twist.angular.z;
    });

  watchdog_timer_->start();
}

void ControlSafetyWidget::onEstopToggled(bool checked)
{
  if (checked) {
    estop_button_->setText("¡E-STOP ACTIVADO!  |  PULSAR PARA REARMAR");
    onEstopTimerTick();
    estop_pub_timer_->start();

    if (cancel_goal_client_ && cancel_goal_client_->service_is_ready()) {
      auto req = std::make_shared<action_msgs::srv::CancelGoal::Request>();
      cancel_goal_client_->async_send_request(req);
    }
  } else {
    estop_pub_timer_->stop();
    estop_button_->setText("SISTEMA OPERATIVO  |  PULSAR PARA E-STOP");
  }
}

void ControlSafetyWidget::onEstopTimerTick()
{
  if (!cmd_vel_pub_) {
    return;
  }
  geometry_msgs::msg::Twist stop_msg;
  stop_msg.linear.x = 0.0;
  stop_msg.linear.y = 0.0;
  stop_msg.linear.z = 0.0;
  stop_msg.angular.x = 0.0;
  stop_msg.angular.y = 0.0;
  stop_msg.angular.z = 0.0;
  cmd_vel_pub_->publish(stop_msg);
}

void ControlSafetyWidget::onWatchdogTimerTick()
{
  const auto now = std::chrono::steady_clock::now();

  // 1. Watchdog de Odometria (/odom)
  bool odom_ok = false;
  double lin = 0.0;
  double ang = 0.0;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (odom_received_once_) {
      const double elapsed = std::chrono::duration<double>(now - last_odom_rx_).count();
      if (elapsed <= kOdomTimeoutSec) {
        odom_ok = true;
        lin = current_lin_vel_;
        ang = current_ang_vel_;
      }
    }
  }

  applyOdomAvailableStyle(odom_ok);
  if (odom_ok) {
    const bool stopped = (std::abs(lin) < 0.01 && std::abs(ang) < 0.02);
    odom_vel_label_->setText(
      QString("Vel. Real: %1 m/s  |  %2 rad/s  [%3]")
        .arg(lin, 0, 'f', 2)
        .arg(ang, 0, 'f', 2)
        .arg(stopped ? "DETENIDO" : "EN MOVIMIENTO"));
  }

  // 2. Watchdog de /controller_server
  if (!controller_param_client_) {
    return;
  }

  const bool service_ready = controller_param_client_->service_is_ready();
  if (!service_ready) {
    controller_online_ = false;
    initial_params_fetched_ = false;
    waiting_param_response_ = false;
    applyControllerAvailableStyle(false, "No Data (/controller_server)");
    return;
  }

  if (waiting_param_response_) {
    const double wait_sec = std::chrono::duration<double>(now - last_param_request_time_).count();
    if (wait_sec > kParamResponseTimeoutSec) {
      waiting_param_response_ = false;
      applyControllerAvailableStyle(false, "No Data (Timeout DWB)");
      return;
    }
  }

  if (!controller_online_ || !initial_params_fetched_) {
    controller_online_ = true;
    applyControllerAvailableStyle(true, "Conectado (/controller_server)");
    if (!waiting_param_response_) {
      requestInitialControllerParams();
    }
  }
}

void ControlSafetyWidget::requestInitialControllerParams()
{
  if (!controller_param_client_) {
    return;
  }

  waiting_param_response_ = true;
  last_param_request_time_ = std::chrono::steady_clock::now();

  const std::vector<std::string> names = {
    "FollowPath.max_vel_x",
    "FollowPath.max_vel_theta"
  };

  controller_param_client_->get_parameters(
    names,
    [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      try {
        const auto params = future.get();
        double lin = linear_spin_->value();
        double ang = angular_spin_->value();
        bool found_any = false;

        for (const auto & p : params) {
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            if (p.get_name() == "FollowPath.max_vel_x") {
              lin = p.as_double();
              found_any = true;
            } else if (p.get_name() == "FollowPath.max_vel_theta") {
              ang = p.as_double();
              found_any = true;
            }
          }
        }

        QMetaObject::invokeMethod(
          this,
          [this, lin, ang, found_any]() {
            waiting_param_response_ = false;
            initial_params_fetched_ = true;
            if (found_any) {
              setUiVelocities(lin, ang);
              applyControllerAvailableStyle(true, "Sincronizado con DWB");
            } else {
              applyControllerAvailableStyle(true, "Activo (params por defecto)");
            }
          },
          Qt::QueuedConnection);
      } catch (...) {
        QMetaObject::invokeMethod(
          this,
          [this]() {
            waiting_param_response_ = false;
            applyControllerAvailableStyle(false, "No Data (Error lectura)");
          },
          Qt::QueuedConnection);
      }
    });
}

void ControlSafetyWidget::setUiVelocities(double max_lin, double max_ang)
{
  const double clamped_lin = std::max(kMinLinVel, std::min(kMaxLinVel, max_lin));
  const double clamped_ang = std::max(kMinAngVel, std::min(kMaxAngVel, max_ang));

  const QSignalBlocker b1(linear_slider_);
  const QSignalBlocker b2(linear_spin_);
  const QSignalBlocker b3(angular_slider_);
  const QSignalBlocker b4(angular_spin_);

  linear_spin_->setValue(clamped_lin);
  linear_slider_->setValue(static_cast<int>(std::round(clamped_lin * 100.0)));
  angular_spin_->setValue(clamped_ang);
  angular_slider_->setValue(static_cast<int>(std::round(clamped_ang * 100.0)));
}

void ControlSafetyWidget::onLinearSliderChanged(int value)
{
  const double val = static_cast<double>(value) / 100.0;
  {
    const QSignalBlocker blocker(linear_spin_);
    linear_spin_->setValue(val);
  }
  param_debounce_timer_->start();
}

void ControlSafetyWidget::onLinearSpinChanged(double value)
{
  {
    const QSignalBlocker blocker(linear_slider_);
    linear_slider_->setValue(static_cast<int>(std::round(value * 100.0)));
  }
  param_debounce_timer_->start();
}

void ControlSafetyWidget::onAngularSliderChanged(int value)
{
  const double val = static_cast<double>(value) / 100.0;
  {
    const QSignalBlocker blocker(angular_spin_);
    angular_spin_->setValue(val);
  }
  param_debounce_timer_->start();
}

void ControlSafetyWidget::onAngularSpinChanged(double value)
{
  {
    const QSignalBlocker blocker(angular_slider_);
    angular_slider_->setValue(static_cast<int>(std::round(value * 100.0)));
  }
  param_debounce_timer_->start();
}

void ControlSafetyWidget::applyLinearSlow()
{
  setUiVelocities(0.15, angular_spin_->value());
  sendVelocityParameters();
}

void ControlSafetyWidget::applyLinearNormal()
{
  setUiVelocities(kNormalLinVel, angular_spin_->value());
  sendVelocityParameters();
}

void ControlSafetyWidget::applyLinearMax()
{
  setUiVelocities(0.50, angular_spin_->value());
  sendVelocityParameters();
}

void ControlSafetyWidget::applyAngularSlow()
{
  setUiVelocities(linear_spin_->value(), 0.50);
  sendVelocityParameters();
}

void ControlSafetyWidget::applyAngularNormal()
{
  setUiVelocities(linear_spin_->value(), kNormalAngVel);
  sendVelocityParameters();
}

void ControlSafetyWidget::applyAngularMax()
{
  setUiVelocities(linear_spin_->value(), 1.80);
  sendVelocityParameters();
}

void ControlSafetyWidget::sendVelocityParameters()
{
  if (!controller_param_client_ || !controller_param_client_->service_is_ready()) {
    applyControllerAvailableStyle(false, "No Data (/controller_server)");
    return;
  }

  const double lin = linear_spin_->value();
  const double ang = angular_spin_->value();

  waiting_param_response_ = true;
  last_param_request_time_ = std::chrono::steady_clock::now();

  const std::vector<rclcpp::Parameter> params = {
    rclcpp::Parameter("FollowPath.max_vel_x", lin),
    rclcpp::Parameter("FollowPath.max_speed_xy", lin),
    rclcpp::Parameter("FollowPath.max_vel_theta", ang)
  };

  controller_param_client_->set_parameters(
    params,
    [this, lin, ang](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> future) {
      try {
        const auto results = future.get();
        bool any_ok = false;
        for (const auto & r : results) {
          if (r.successful) {
            any_ok = true;
          }
        }
        QMetaObject::invokeMethod(
          this,
          [this, any_ok, lin, ang]() {
            waiting_param_response_ = false;
            if (any_ok) {
              applyControllerAvailableStyle(
                true,
                QString("Aplicado: %1 m/s | %2 rad/s").arg(lin, 0, 'f', 2).arg(ang, 0, 'f', 2));
            } else {
              applyControllerAvailableStyle(true, "Aviso: parametro rechazado");
            }
          },
          Qt::QueuedConnection);
      } catch (...) {
        QMetaObject::invokeMethod(
          this,
          [this]() {
            waiting_param_response_ = false;
            applyControllerAvailableStyle(false, "No Data (Fallo al aplicar)");
          },
          Qt::QueuedConnection);
      }
    });
}

void ControlSafetyWidget::applyOdomAvailableStyle(bool available)
{
  if (available) {
    odom_vel_label_->setStyleSheet(
      "background-color: #e8f5e9; color: #1b5e20; border: 1px solid #a5d6a7;"
      "border-radius: 4px; padding: 4px; font-weight: bold; font-size: 11px;");
  } else {
    odom_vel_label_->setText("Odometria: No Data (/odom)");
    odom_vel_label_->setStyleSheet(
      "background-color: #e0e0e0; color: #616161; border: 1px solid #bdbdbd;"
      "border-radius: 4px; padding: 4px; font-weight: bold; font-size: 11px;");
  }
}

void ControlSafetyWidget::applyControllerAvailableStyle(bool available, const QString & status_text)
{
  linear_slider_->setEnabled(available);
  linear_spin_->setEnabled(available);
  btn_lin_slow_->setEnabled(available);
  btn_lin_normal_->setEnabled(available);
  btn_lin_max_->setEnabled(available);

  angular_slider_->setEnabled(available);
  angular_spin_->setEnabled(available);
  btn_ang_slow_->setEnabled(available);
  btn_ang_normal_->setEnabled(available);
  btn_ang_max_->setEnabled(available);

  controller_status_label_->setText(status_text);

  const QString active_btn_style = "";
  const QString muted_btn_style =
    "QPushButton:disabled { background-color: #dcdcdc; color: #8c8c8c; border: 1px solid #c0c0c0; padding: 4px; }";

  if (available) {
    speed_group_->setStyleSheet("");
    controller_status_label_->setStyleSheet("color: #2e7d32; font-weight: bold; font-size: 11px;");
    btn_lin_slow_->setStyleSheet(active_btn_style);
    btn_lin_normal_->setStyleSheet(active_btn_style);
    btn_lin_max_->setStyleSheet(active_btn_style);
    btn_ang_slow_->setStyleSheet(active_btn_style);
    btn_ang_normal_->setStyleSheet(active_btn_style);
    btn_ang_max_->setStyleSheet(active_btn_style);
  } else {
    speed_group_->setStyleSheet(
      "QGroupBox { color: #757575; border: 1px solid #bdbdbd; border-radius: 4px; margin-top: 6px; }"
      "QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }");
    controller_status_label_->setStyleSheet("color: #757575; font-weight: bold; font-size: 11px;");
    btn_lin_slow_->setStyleSheet(muted_btn_style);
    btn_lin_normal_->setStyleSheet(muted_btn_style);
    btn_lin_max_->setStyleSheet(muted_btn_style);
    btn_ang_slow_->setStyleSheet(muted_btn_style);
    btn_ang_normal_->setStyleSheet(muted_btn_style);
    btn_ang_max_->setStyleSheet(muted_btn_style);
  }
}

}  // namespace rosbot_rviz_panel

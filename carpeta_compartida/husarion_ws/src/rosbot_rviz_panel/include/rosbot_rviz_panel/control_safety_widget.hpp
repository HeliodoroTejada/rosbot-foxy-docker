#ifndef ROSBOT_RVIZ_PANEL__CONTROL_SAFETY_WIDGET_HPP_
#define ROSBOT_RVIZ_PANEL__CONTROL_SAFETY_WIDGET_HPP_

#include <chrono>
#include <mutex>

#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QTimer>
#include <QWidget>

#include <action_msgs/srv/cancel_goal.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rosbot_rviz_panel
{

class ControlSafetyWidget : public QWidget
{
  Q_OBJECT

public:
  explicit ControlSafetyWidget(QWidget * parent = nullptr);
  ~ControlSafetyWidget() override = default;

  void initialize(const rclcpp::Node::SharedPtr & node);

private slots:
  void onEstopToggled(bool checked);
  void onEstopTimerTick();
  void onWatchdogTimerTick();

  void onLinearSliderChanged(int value);
  void onLinearSpinChanged(double value);
  void onAngularSliderChanged(int value);
  void onAngularSpinChanged(double value);

  void applyLinearSlow();
  void applyLinearNormal();
  void applyLinearMax();

  void applyAngularSlow();
  void applyAngularNormal();
  void applyAngularMax();

  void sendVelocityParameters();

private:
  void setupUi();
  void applyControllerAvailableStyle(bool available, const QString & status_text);
  void applyOdomAvailableStyle(bool available);
  void requestInitialControllerParams();
  void setUiVelocities(double max_lin, double max_ang);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_goal_client_;
  rclcpp::AsyncParametersClient::SharedPtr controller_param_client_;

  // Widgets E-Stop y Telemetria Odom
  QPushButton * estop_button_{nullptr};
  QLabel * odom_vel_label_{nullptr};

  // Widgets Limitador de Velocidad
  QGroupBox * speed_group_{nullptr};
  QLabel * controller_status_label_{nullptr};

  QSlider * linear_slider_{nullptr};
  QDoubleSpinBox * linear_spin_{nullptr};
  QPushButton * btn_lin_slow_{nullptr};
  QPushButton * btn_lin_normal_{nullptr};
  QPushButton * btn_lin_max_{nullptr};

  QSlider * angular_slider_{nullptr};
  QDoubleSpinBox * angular_spin_{nullptr};
  QPushButton * btn_ang_slow_{nullptr};
  QPushButton * btn_ang_normal_{nullptr};
  QPushButton * btn_ang_max_{nullptr};

  // Temporizadores Qt (hilo GUI)
  QTimer * estop_pub_timer_{nullptr};
  QTimer * watchdog_timer_{nullptr};
  QTimer * param_debounce_timer_{nullptr};

  // Estado compartido con callbacks ROS (protegido por mutex)
  std::mutex odom_mutex_;
  bool odom_received_once_{false};
  std::chrono::steady_clock::time_point last_odom_rx_;
  double current_lin_vel_{0.0};
  double current_ang_vel_{0.0};

  // Estado del watchdog de controller_server
  bool controller_online_{false};
  bool initial_params_fetched_{false};
  bool waiting_param_response_{false};
  std::chrono::steady_clock::time_point last_param_request_time_;
};

}  // namespace rosbot_rviz_panel

#endif  // ROSBOT_RVIZ_PANEL__CONTROL_SAFETY_WIDGET_HPP_

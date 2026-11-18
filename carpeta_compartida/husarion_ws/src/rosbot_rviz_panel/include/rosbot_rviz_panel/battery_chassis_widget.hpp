#ifndef ROSBOT_RVIZ_PANEL__BATTERY_CHASSIS_WIDGET_HPP_
#define ROSBOT_RVIZ_PANEL__BATTERY_CHASSIS_WIDGET_HPP_

#include <chrono>
#include <cstdint>
#include <mutex>

#include <QGroupBox>
#include <QLabel>
#include <QProgressBar>
#include <QTimer>
#include <QWidget>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/range.hpp>

namespace rosbot_rviz_panel
{

class BatteryChassisWidget : public QWidget
{
  Q_OBJECT

public:
  explicit BatteryChassisWidget(QWidget * parent = nullptr);
  ~BatteryChassisWidget() override = default;

  void initialize(const rclcpp::Node::SharedPtr & node);

private slots:
  void onWatchdogTimerTick();

private:
  struct RangeChannel
  {
    bool rx_once{false};
    std::chrono::steady_clock::time_point last_rx{};
    double range{0.0};
    double min_range{0.0};
    double max_range{0.0};
  };

  void setupUi();
  void applyBatteryNoDataStyle();
  void applyBatteryActiveStyle(double voltage, int percent, uint8_t status);
  void applyRangeNoDataStyle();
  void applyImuNoDataStyle();
  static void updateRangeCard(
    QLabel * label, const QString & title, const RangeChannel & ch, bool ok);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  // Bloque Bateria
  QGroupBox * battery_group_{nullptr};
  QProgressBar * battery_bar_{nullptr};
  QLabel * battery_voltage_label_{nullptr};
  QLabel * battery_status_label_{nullptr};

  // Bloque 4 Sensores de Proximidad (/range)
  QGroupBox * range_group_{nullptr};
  QLabel * range_fl_label_{nullptr};
  QLabel * range_fr_label_{nullptr};
  QLabel * range_rl_label_{nullptr};
  QLabel * range_rr_label_{nullptr};

  // Bloque IMU (/imu)
  QGroupBox * imu_group_{nullptr};
  QLabel * imu_attitude_label_{nullptr};
  QLabel * imu_gyro_label_{nullptr};

  QTimer * watchdog_timer_{nullptr};

  // Datos protegidos por mutex
  std::mutex data_mutex_;

  bool battery_rx_once_{false};
  std::chrono::steady_clock::time_point last_battery_rx_{};
  double battery_voltage_{0.0};
  double battery_percentage_{-1.0};
  uint8_t battery_status_{0};

  RangeChannel range_fl_;
  RangeChannel range_fr_;
  RangeChannel range_rl_;
  RangeChannel range_rr_;

  bool imu_rx_once_{false};
  std::chrono::steady_clock::time_point last_imu_rx_{};
  double roll_deg_{0.0};
  double pitch_deg_{0.0};
  double yaw_rate_{0.0};
};

}  // namespace rosbot_rviz_panel

#endif  // ROSBOT_RVIZ_PANEL__BATTERY_CHASSIS_WIDGET_HPP_

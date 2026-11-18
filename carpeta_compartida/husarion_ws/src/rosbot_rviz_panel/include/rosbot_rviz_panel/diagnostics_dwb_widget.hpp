#ifndef ROSBOT_RVIZ_PANEL__DIAGNOSTICS_DWB_WIDGET_HPP_
#define ROSBOT_RVIZ_PANEL__DIAGNOSTICS_DWB_WIDGET_HPP_

#include <chrono>
#include <cstddef>
#include <deque>
#include <mutex>

#include <QGroupBox>
#include <QLabel>
#include <QTableWidget>
#include <QTimer>
#include <QWidget>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace rosbot_rviz_panel
{

class DiagnosticsDwbWidget : public QWidget
{
  Q_OBJECT

public:
  explicit DiagnosticsDwbWidget(QWidget * parent = nullptr);
  ~DiagnosticsDwbWidget() override = default;

  void initialize(const rclcpp::Node::SharedPtr & node);

private slots:
  void onRefreshTimerTick();

private:
  struct TopicStats
  {
    bool rx_once{false};
    std::chrono::steady_clock::time_point last_rx{};
    std::deque<std::chrono::steady_clock::time_point> rx_times;
    std::deque<double> delay_ms_history;
    double baseline_delay_ms{-1.0};
    double last_delay_ms{0.0};
    size_t last_bytes{0};
    size_t extra_count{0};
  };

  void setupUi();
  void recordSample(
    TopicStats & stats, const builtin_interfaces::msg::Time & stamp,
    size_t payload_bytes, size_t extra_count);
  void updateTopicRow(int row, const QString & topic_name, const TopicStats & stats, bool ok, bool is_cloud);

  rclcpp::Node::SharedPtr node_;
  bool use_sim_time_{false};

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr dwb_marker_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_plan_sub_;

  // UI: Tabla de latencias y ancho de banda
  QGroupBox * topics_group_{nullptr};
  QTableWidget * topics_table_{nullptr};
  QLabel * cloud_budget_label_{nullptr};

  // UI: Telemetria del controlador DWB parcheado
  QGroupBox * dwb_group_{nullptr};
  QLabel * dwb_status_label_{nullptr};
  QLabel * dwb_candidates_label_{nullptr};
  QLabel * dwb_plan_label_{nullptr};

  QTimer * refresh_timer_{nullptr};

  std::mutex data_mutex_;
  TopicStats pose_stats_;
  TopicStats odom_stats_;
  TopicStats scan_stats_;
  TopicStats cloud_stats_;
  TopicStats dwb_stats_;

  bool local_plan_rx_once_{false};
  std::chrono::steady_clock::time_point last_local_plan_rx_{};
  size_t local_plan_poses_{0};
  double local_plan_length_m_{0.0};
};

}  // namespace rosbot_rviz_panel

#endif  // ROSBOT_RVIZ_PANEL__DIAGNOSTICS_DWB_WIDGET_HPP_

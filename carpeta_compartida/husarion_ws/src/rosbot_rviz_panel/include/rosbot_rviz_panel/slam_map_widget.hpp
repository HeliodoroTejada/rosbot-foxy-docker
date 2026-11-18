#ifndef ROSBOT_RVIZ_PANEL__SLAM_MAP_WIDGET_HPP_
#define ROSBOT_RVIZ_PANEL__SLAM_MAP_WIDGET_HPP_

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <vector>

#include <QCheckBox>
#include <QGroupBox>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QPointF>
#include <QPushButton>
#include <QTimer>
#include <QWidget>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace rosbot_rviz_panel
{

class TacticalMapCanvas : public QWidget
{
  Q_OBJECT

public:
  explicit TacticalMapCanvas(QWidget * parent = nullptr);

  void setMapData(
    const QImage & image, double resolution, double origin_x, double origin_y, bool valid);
  void setRobotPose(double x, double y, double yaw, bool valid);
  void setGlobalPath(const std::vector<QPointF> & path_world);
  void setGoalPose(double x, double y, double yaw, bool valid);

  void zoomIn();
  void zoomOut();
  void resetView();
  void setFollowRobot(bool follow);
  bool followRobot() const { return follow_robot_; }

signals:
  void goalSelected(double x, double y, double yaw);
  void followRobotChanged(bool follow);

protected:
  void paintEvent(QPaintEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void mouseReleaseEvent(QMouseEvent * event) override;
  void wheelEvent(QWheelEvent * event) override;

private:
  QPointF worldToImage(double wx, double wy) const;
  QPointF imageToWorld(const QPointF & img_pt) const;
  QPointF widgetToImage(const QPointF & widget_pt) const;
  void computeBaseTransform(double & base_scale, double & offset_x, double & offset_y) const;

  QImage map_image_;
  bool map_valid_{false};
  double resolution_{0.05};
  double origin_x_{0.0};
  double origin_y_{0.0};

  bool robot_valid_{false};
  double robot_x_{0.0};
  double robot_y_{0.0};
  double robot_yaw_{0.0};
  std::vector<QPointF> trail_world_;

  std::vector<QPointF> path_world_;

  bool goal_valid_{false};
  double goal_x_{0.0};
  double goal_y_{0.0};
  double goal_yaw_{0.0};

  // Vista, zoom y desplazamiento (pan)
  double zoom_factor_{1.0};
  double pan_x_{0.0};
  double pan_y_{0.0};
  bool follow_robot_{false};

  // Arrastre con boton izquierdo para desplazarse en el plano
  bool is_panning_{false};
  QPointF last_pan_pos_;

  // Clic/arrastre con boton derecho para enviar meta 2D
  bool is_dragging_goal_{false};
  QPointF drag_start_world_;
  QPointF drag_current_world_;
};

class SlamMapWidget : public QWidget
{
  Q_OBJECT

public:
  explicit SlamMapWidget(QWidget * parent = nullptr);
  ~SlamMapWidget() override = default;

  void initialize(const rclcpp::Node::SharedPtr & node);

private slots:
  void onRefreshTimerTick();
  void onGoalSelected(double x, double y, double yaw);
  void onSaveMapClicked();

private:
  void setupUi();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // UI
  QGroupBox * map_group_{nullptr};
  TacticalMapCanvas * map_canvas_{nullptr};
  QCheckBox * follow_check_{nullptr};
  QLabel * pose_label_{nullptr};
  QLabel * map_info_label_{nullptr};

  QGroupBox * save_group_{nullptr};
  QLineEdit * map_name_edit_{nullptr};
  QPushButton * save_map_btn_{nullptr};
  QLabel * save_status_label_{nullptr};

  QTimer * refresh_timer_{nullptr};

  // Datos protegidos por mutex
  std::mutex data_mutex_;
  bool map_rx_once_{false};
  bool map_dirty_{false};
  std::chrono::steady_clock::time_point last_map_rx_{};
  QImage pending_map_image_;
  double map_resolution_{0.05};
  double map_origin_x_{0.0};
  double map_origin_y_{0.0};
  int map_width_{0};
  int map_height_{0};

  bool path_dirty_{false};
  std::vector<QPointF> pending_path_;

  std::atomic<bool> is_saving_{false};
};

}  // namespace rosbot_rviz_panel

#endif  // ROSBOT_RVIZ_PANEL__SLAM_MAP_WIDGET_HPP_

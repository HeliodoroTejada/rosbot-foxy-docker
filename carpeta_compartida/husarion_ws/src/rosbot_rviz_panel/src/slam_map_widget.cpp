#include "rosbot_rviz_panel/slam_map_widget.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <thread>

#include <QDir>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QMetaObject>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QVBoxLayout>
#include <QWheelEvent>

namespace rosbot_rviz_panel
{

namespace
{
constexpr double kMapTimeoutSec = 6.0;
constexpr double kRadToDeg = 57.29577951308232;
constexpr size_t kMaxTrailPoints = 300;
}  // namespace

// ============================================================================
// TacticalMapCanvas
// ============================================================================

TacticalMapCanvas::TacticalMapCanvas(QWidget * parent)
: QWidget(parent)
{
  setMinimumHeight(230);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  setMouseTracking(true);
}

void TacticalMapCanvas::setMapData(
  const QImage & image, double resolution, double origin_x, double origin_y, bool valid)
{
  map_valid_ = valid;
  if (valid) {
    map_image_ = image;
    resolution_ = (resolution > 1e-6) ? resolution : 0.05;
    origin_x_ = origin_x;
    origin_y_ = origin_y;
  } else {
    map_image_ = QImage();
  }
  update();
}

void TacticalMapCanvas::setRobotPose(double x, double y, double yaw, bool valid)
{
  robot_valid_ = valid;
  if (valid) {
    robot_x_ = x;
    robot_y_ = y;
    robot_yaw_ = yaw;

    const QPointF pt(x, y);
    if (trail_world_.empty()) {
      trail_world_.push_back(pt);
    } else {
      const double dx = pt.x() - trail_world_.back().x();
      const double dy = pt.y() - trail_world_.back().y();
      if ((dx * dx + dy * dy) >= 0.05 * 0.05) {
        trail_world_.push_back(pt);
        if (trail_world_.size() > kMaxTrailPoints) {
          trail_world_.erase(trail_world_.begin());
        }
      }
    }
  }
  update();
}

void TacticalMapCanvas::setGlobalPath(const std::vector<QPointF> & path_world)
{
  path_world_ = path_world;
  update();
}

void TacticalMapCanvas::setGoalPose(double x, double y, double yaw, bool valid)
{
  goal_valid_ = valid;
  goal_x_ = x;
  goal_y_ = y;
  goal_yaw_ = yaw;
  update();
}

void TacticalMapCanvas::zoomIn()
{
  const double old_zoom = zoom_factor_;
  zoom_factor_ = std::min(12.0, zoom_factor_ * 1.25);
  if (!follow_robot_) {
    const double ratio = zoom_factor_ / old_zoom;
    pan_x_ *= ratio;
    pan_y_ *= ratio;
  }
  update();
}

void TacticalMapCanvas::zoomOut()
{
  const double old_zoom = zoom_factor_;
  zoom_factor_ = std::max(0.5, zoom_factor_ / 1.25);
  if (!follow_robot_) {
    const double ratio = zoom_factor_ / old_zoom;
    pan_x_ *= ratio;
    pan_y_ *= ratio;
  }
  update();
}

void TacticalMapCanvas::resetView()
{
  zoom_factor_ = 1.0;
  pan_x_ = 0.0;
  pan_y_ = 0.0;
  if (follow_robot_) {
    follow_robot_ = false;
    emit followRobotChanged(false);
  }
  update();
}

void TacticalMapCanvas::setFollowRobot(bool follow)
{
  follow_robot_ = follow;
  if (follow_robot_) {
    pan_x_ = 0.0;
    pan_y_ = 0.0;
    if (zoom_factor_ < 1.5) {
      zoom_factor_ = 2.0;
    }
  }
  update();
}

QPointF TacticalMapCanvas::worldToImage(double wx, double wy) const
{
  const double img_x = (wx - origin_x_) / resolution_;
  const double img_y = static_cast<double>(map_image_.height()) - ((wy - origin_y_) / resolution_);
  return QPointF(img_x, img_y);
}

QPointF TacticalMapCanvas::imageToWorld(const QPointF & img_pt) const
{
  const double wx = origin_x_ + img_pt.x() * resolution_;
  const double wy = origin_y_ + (static_cast<double>(map_image_.height()) - img_pt.y()) * resolution_;
  return QPointF(wx, wy);
}

void TacticalMapCanvas::computeBaseTransform(
  double & total_scale, double & offset_x, double & offset_y) const
{
  const double w = static_cast<double>(width());
  const double h = static_cast<double>(height());
  const double iw = static_cast<double>(map_image_.width());
  const double ih = static_cast<double>(map_image_.height());

  const double fit_scale = std::min(w / iw, h / ih);
  total_scale = fit_scale * zoom_factor_;

  if (follow_robot_ && robot_valid_) {
    const QPointF r_img = worldToImage(robot_x_, robot_y_);
    offset_x = (w * 0.5) - (r_img.x() * total_scale);
    offset_y = (h * 0.5) - (r_img.y() * total_scale);
  } else {
    offset_x = (w - iw * total_scale) * 0.5 + pan_x_;
    offset_y = (h - ih * total_scale) * 0.5 + pan_y_;
  }
}

QPointF TacticalMapCanvas::widgetToImage(const QPointF & widget_pt) const
{
  double scale = 1.0, ox = 0.0, oy = 0.0;
  computeBaseTransform(scale, ox, oy);
  return QPointF((widget_pt.x() - ox) / scale, (widget_pt.y() - oy) / scale);
}

void TacticalMapCanvas::paintEvent(QPaintEvent * event)
{
  (void)event;
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing, true);

  // Fondo neutro oscuro tipo consola tactica
  p.fillRect(rect(), QColor("#263238"));

  if (!map_valid_ || map_image_.isNull()) {
    p.setPen(QColor("#b0bec5"));
    p.setFont(QFont("Sans", 10, QFont::Bold));
    p.drawText(rect(), Qt::AlignCenter, "No Data (/map)\nEsperando mapa de slam_toolbox...");
    return;
  }

  double scale = 1.0, ox = 0.0, oy = 0.0;
  computeBaseTransform(scale, ox, oy);

  auto worldToScreen = [&](double wx, double wy) -> QPointF {
    const QPointF img_pt = worldToImage(wx, wy);
    return QPointF(ox + img_pt.x() * scale, oy + img_pt.y() * scale);
  };

  // 1. Dibujar OccupancyGrid
  const QRectF target_rect(
    ox, oy, map_image_.width() * scale, map_image_.height() * scale);
  p.setRenderHint(QPainter::SmoothPixmapTransform, false);
  p.drawImage(target_rect, map_image_);
  p.setRenderHint(QPainter::SmoothPixmapTransform, true);

  // 2. Cuadricula metrica sutil (1 m)
  const double px_per_meter = scale / resolution_;
  if (px_per_meter >= 12.0) {
    p.setPen(QPen(QColor(120, 144, 156, 70), 1.0));
    const double world_min_x = origin_x_;
    const double world_max_x = origin_x_ + map_image_.width() * resolution_;
    const double world_min_y = origin_y_;
    const double world_max_y = origin_y_ + map_image_.height() * resolution_;

    for (double gx = std::ceil(world_min_x); gx <= world_max_x; gx += 1.0) {
      const QPointF top = worldToScreen(gx, world_max_y);
      const QPointF bot = worldToScreen(gx, world_min_y);
      p.drawLine(top, bot);
    }
    for (double gy = std::ceil(world_min_y); gy <= world_max_y; gy += 1.0) {
      const QPointF left = worldToScreen(world_min_x, gy);
      const QPointF right = worldToScreen(world_max_x, gy);
      p.drawLine(left, right);
    }
  }

  // 3. Estela de trayectoria recorrida
  if (trail_world_.size() >= 2) {
    QPainterPath trail_path;
    trail_path.moveTo(worldToScreen(trail_world_[0].x(), trail_world_[0].y()));
    for (size_t i = 1; i < trail_world_.size(); ++i) {
      trail_path.lineTo(worldToScreen(trail_world_[i].x(), trail_world_[i].y()));
    }
    p.setPen(QPen(QColor(255, 152, 0, 180), 2.0));
    p.setBrush(Qt::NoBrush);
    p.drawPath(trail_path);
  }

  // 4. Ruta global planificada de Nav2
  if (path_world_.size() >= 2) {
    QPainterPath nav_path;
    nav_path.moveTo(worldToScreen(path_world_[0].x(), path_world_[0].y()));
    for (size_t i = 1; i < path_world_.size(); ++i) {
      nav_path.lineTo(worldToScreen(path_world_[i].x(), path_world_[i].y()));
    }
    p.setPen(QPen(QColor("#00acc1"), 2.5));
    p.setBrush(Qt::NoBrush);
    p.drawPath(nav_path);
  }

  // 5. Meta activa (/goal_pose)
  if (goal_valid_) {
    const QPointF g_scr = worldToScreen(goal_x_, goal_y_);
    p.setPen(QPen(QColor("#2e7d32"), 2.0));
    p.setBrush(QColor(76, 175, 80, 180));
    p.drawEllipse(g_scr, 6.0, 6.0);

    const QPointF tip(
      g_scr.x() + 14.0 * std::cos(goal_yaw_),
      g_scr.y() - 14.0 * std::sin(goal_yaw_));
    p.drawLine(g_scr, tip);
  }

  // 6. Previsualizacion mientras el usuario arrastra una nueva meta con boton derecho
  if (is_dragging_goal_) {
    const QPointF s_scr = worldToScreen(drag_start_world_.x(), drag_start_world_.y());
    const QPointF c_scr = worldToScreen(drag_current_world_.x(), drag_current_world_.y());
    p.setPen(QPen(QColor("#d32f2f"), 2.0, Qt::DashLine));
    p.setBrush(QColor(244, 67, 54, 150));
    p.drawEllipse(s_scr, 6.0, 6.0);
    p.drawLine(s_scr, c_scr);
  }

  // 7. Posicion y orientacion del ROSbot 2 PRO
  if (robot_valid_) {
    const QPointF r_scr = worldToScreen(robot_x_, robot_y_);
    const double radius = std::max(7.0, 0.14 * px_per_meter);

    p.setPen(QPen(Qt::white, 2.0));
    p.setBrush(QColor("#1565c0"));
    p.drawEllipse(r_scr, radius, radius);

    // Triangulo de rumbo
    const double ca = std::cos(robot_yaw_);
    const double sa = -std::sin(robot_yaw_);
    const double pa_x = -sa;
    const double pa_y = ca;

    QPolygonF nose;
    nose << QPointF(r_scr.x() + (radius + 5.0) * ca, r_scr.y() + (radius + 5.0) * sa)
         << QPointF(r_scr.x() + (radius * 0.4) * pa_x, r_scr.y() + (radius * 0.4) * pa_y)
         << QPointF(r_scr.x() - (radius * 0.4) * pa_x, r_scr.y() - (radius * 0.4) * pa_y);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor("#ffeb3b"));
    p.drawPolygon(nose);
  }

  // 8. Leyenda inferior discreta
  p.setPen(Qt::NoPen);
  p.setBrush(QColor(20, 26, 30, 175));
  p.drawRect(0, height() - 18, width(), 18);
  p.setPen(QColor("#eceff1"));
  p.setFont(QFont("Sans", 8));
  p.drawText(
    QRect(6, height() - 18, width() - 12, 18),
    Qt::AlignVCenter | Qt::AlignLeft,
    "Clic Der: Meta (/goal_pose)  |  Arrastrar Izq: Mover mapa  |  Rueda: Zoom");
}

void TacticalMapCanvas::mousePressEvent(QMouseEvent * event)
{
  if (!map_valid_) {
    return;
  }

  if (event->button() == Qt::RightButton) {
    const QPointF img_pt = widgetToImage(event->localPos());
    drag_start_world_ = imageToWorld(img_pt);
    drag_current_world_ = drag_start_world_;
    is_dragging_goal_ = true;
    update();
  } else if (event->button() == Qt::LeftButton) {
    if (follow_robot_) {
      double scale = 1.0, cur_ox = 0.0, cur_oy = 0.0;
      computeBaseTransform(scale, cur_ox, cur_oy);
      const double w = static_cast<double>(width());
      const double h = static_cast<double>(height());
      const double iw = static_cast<double>(map_image_.width());
      const double ih = static_cast<double>(map_image_.height());
      pan_x_ = cur_ox - (w - iw * scale) * 0.5;
      pan_y_ = cur_oy - (h - ih * scale) * 0.5;
      follow_robot_ = false;
      emit followRobotChanged(false);
    }
    is_panning_ = true;
    last_pan_pos_ = event->localPos();
    setCursor(Qt::ClosedHandCursor);
  }
}

void TacticalMapCanvas::mouseMoveEvent(QMouseEvent * event)
{
  if (is_dragging_goal_) {
    const QPointF img_pt = widgetToImage(event->localPos());
    drag_current_world_ = imageToWorld(img_pt);
    update();
  } else if (is_panning_) {
    const QPointF delta = event->localPos() - last_pan_pos_;
    last_pan_pos_ = event->localPos();
    pan_x_ += delta.x();
    pan_y_ += delta.y();
    update();
  }
}

void TacticalMapCanvas::mouseReleaseEvent(QMouseEvent * event)
{
  if (is_dragging_goal_ && event->button() == Qt::RightButton) {
    is_dragging_goal_ = false;
    const QPointF img_pt = widgetToImage(event->localPos());
    drag_current_world_ = imageToWorld(img_pt);

    const double dx = drag_current_world_.x() - drag_start_world_.x();
    const double dy = drag_current_world_.y() - drag_start_world_.y();
    double yaw = 0.0;

    if ((dx * dx + dy * dy) >= 0.08 * 0.08) {
      yaw = std::atan2(dy, dx);
    } else if (robot_valid_) {
      yaw = std::atan2(drag_start_world_.y() - robot_y_, drag_start_world_.x() - robot_x_);
    }

    setGoalPose(drag_start_world_.x(), drag_start_world_.y(), yaw, true);
    emit goalSelected(drag_start_world_.x(), drag_start_world_.y(), yaw);
    update();
  } else if (is_panning_ && event->button() == Qt::LeftButton) {
    is_panning_ = false;
    unsetCursor();
  }
}

void TacticalMapCanvas::wheelEvent(QWheelEvent * event)
{
  if (!map_valid_) {
    return;
  }
  if (event->angleDelta().y() > 0) {
    zoomIn();
  } else if (event->angleDelta().y() < 0) {
    zoomOut();
  }
}

// ============================================================================
// SlamMapWidget
// ============================================================================

SlamMapWidget::SlamMapWidget(QWidget * parent)
: QWidget(parent)
{
  setupUi();

  refresh_timer_ = new QTimer(this);
  refresh_timer_->setInterval(150);
  connect(refresh_timer_, &QTimer::timeout, this, &SlamMapWidget::onRefreshTimerTick);
}

void SlamMapWidget::setupUi()
{
  auto * root_layout = new QVBoxLayout(this);
  root_layout->setContentsMargins(4, 4, 4, 4);
  root_layout->setSpacing(6);

  // 1. Grupo Minimapa Tactico 2D
  map_group_ = new QGroupBox("Minimapa Tactico SLAM (/map)", this);
  auto * map_layout = new QVBoxLayout(map_group_);
  map_layout->setContentsMargins(6, 6, 6, 6);
  map_layout->setSpacing(5);

  // Barra superior de controles del mapa
  auto * toolbar_row = new QHBoxLayout();
  follow_check_ = new QCheckBox("Seguir robot", map_group_);
  auto * zoom_in_btn = new QPushButton("+", map_group_);
  auto * zoom_out_btn = new QPushButton("-", map_group_);
  auto * fit_btn = new QPushButton("Encajar", map_group_);

  zoom_in_btn->setMaximumWidth(28);
  zoom_out_btn->setMaximumWidth(28);
  fit_btn->setMaximumWidth(62);

  toolbar_row->addWidget(follow_check_);
  toolbar_row->addStretch();
  toolbar_row->addWidget(zoom_in_btn);
  toolbar_row->addWidget(zoom_out_btn);
  toolbar_row->addWidget(fit_btn);
  map_layout->addLayout(toolbar_row);

  // Lienzo interactivo
  map_canvas_ = new TacticalMapCanvas(map_group_);
  map_layout->addWidget(map_canvas_, 1);

  // Telemetria de pose y dimensiones
  pose_label_ = new QLabel("Pose (map): No Data (TF map->base_link)", map_group_);
  pose_label_->setStyleSheet("color: #757575; font-size: 11px;");
  map_info_label_ = new QLabel("Mapa: No Data (/map)", map_group_);
  map_info_label_->setStyleSheet("color: #757575; font-size: 11px;");

  map_layout->addWidget(pose_label_);
  map_layout->addWidget(map_info_label_);

  root_layout->addWidget(map_group_, 1);

  // 2. Grupo Guardado de Mapa
  save_group_ = new QGroupBox("Persistencia de Mapa (slam_toolbox / Nav2)", this);
  auto * save_layout = new QVBoxLayout(save_group_);
  save_layout->setContentsMargins(6, 6, 6, 6);
  save_layout->setSpacing(4);

  auto * save_row = new QHBoxLayout();
  map_name_edit_ = new QLineEdit("rosbot_map", save_group_);
  map_name_edit_->setPlaceholderText("Nombre de la carpeta/mapa...");
  save_map_btn_ = new QPushButton("Guardar Mapa", save_group_);
  save_map_btn_->setEnabled(false);

  save_row->addWidget(map_name_edit_, 1);
  save_row->addWidget(save_map_btn_);
  save_layout->addLayout(save_row);

  save_status_label_ = new QLabel("Destino: maps/<nombre>/<nombre> (.yaml/.pgm/.posegraph)", save_group_);
  save_status_label_->setStyleSheet("color: #616161; font-size: 10px;");
  save_layout->addWidget(save_status_label_);

  root_layout->addWidget(save_group_);

  // Conexiones UI
  connect(zoom_in_btn, &QPushButton::clicked, map_canvas_, &TacticalMapCanvas::zoomIn);
  connect(zoom_out_btn, &QPushButton::clicked, map_canvas_, &TacticalMapCanvas::zoomOut);
  connect(fit_btn, &QPushButton::clicked, map_canvas_, &TacticalMapCanvas::resetView);
  connect(follow_check_, &QCheckBox::toggled, map_canvas_, &TacticalMapCanvas::setFollowRobot);
  connect(map_canvas_, &TacticalMapCanvas::followRobotChanged, follow_check_, &QCheckBox::setChecked);
  connect(map_canvas_, &TacticalMapCanvas::goalSelected, this, &SlamMapWidget::onGoalSelected);
  connect(save_map_btn_, &QPushButton::clicked, this, &SlamMapWidget::onSaveMapClicked);

  setLayout(root_layout);
}

void SlamMapWidget::initialize(const rclcpp::Node::SharedPtr & node)
{
  node_ = node;
  if (!node_) {
    return;
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  goal_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/goal_pose", 10);

  // /map usa durabilidad Transient Local en slam_toolbox
  auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", map_qos,
    [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
      const int w = static_cast<int>(msg->info.width);
      const int h = static_cast<int>(msg->info.height);
      if (w <= 0 || h <= 0 || msg->data.size() < static_cast<size_t>(w * h)) {
        return;
      }

      QImage img(w, h, QImage::Format_RGB32);
      const QRgb unknown_col = qRgb(55, 71, 79);     // -1: sin explorar
      const QRgb free_col = qRgb(245, 247, 248);     // 0: libre
      const QRgb occ_col = qRgb(17, 17, 17);         // >=65: obstaculo

      for (int row = 0; row < h; ++row) {
        auto * scanline = reinterpret_cast<QRgb *>(img.scanLine(h - 1 - row));
        const size_t row_offset = static_cast<size_t>(row) * static_cast<size_t>(w);
        for (int col = 0; col < w; ++col) {
          const int8_t val = msg->data[row_offset + static_cast<size_t>(col)];
          if (val < 0) {
            scanline[col] = unknown_col;
          } else if (val >= 65) {
            scanline[col] = occ_col;
          } else if (val == 0) {
            scanline[col] = free_col;
          } else {
            const int gray = 240 - static_cast<int>(val) * 2;
            const int clamped = std::max(30, std::min(235, gray));
            scanline[col] = qRgb(clamped, clamped, clamped);
          }
        }
      }

      std::lock_guard<std::mutex> lock(data_mutex_);
      map_rx_once_ = true;
      map_dirty_ = true;
      last_map_rx_ = std::chrono::steady_clock::now();
      pending_map_image_ = img;
      map_resolution_ = static_cast<double>(msg->info.resolution);
      map_origin_x_ = msg->info.origin.position.x;
      map_origin_y_ = msg->info.origin.position.y;
      map_width_ = w;
      map_height_ = h;
    });

  path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
    "/transformed_global_plan", rclcpp::QoS(10),
    [this](const nav_msgs::msg::Path::SharedPtr msg) {
      std::vector<QPointF> pts;
      pts.reserve(msg->poses.size());
      for (const auto & ps : msg->poses) {
        pts.emplace_back(ps.pose.position.x, ps.pose.position.y);
      }

      std::lock_guard<std::mutex> lock(data_mutex_);
      pending_path_ = std::move(pts);
      path_dirty_ = true;
    });

  refresh_timer_->start();
}

void SlamMapWidget::onRefreshTimerTick()
{
  const auto now = std::chrono::steady_clock::now();

  bool map_ok = false;
  bool update_map_img = false;
  QImage img;
  double res = 0.05, ox = 0.0, oy = 0.0;
  int w = 0, h = 0;

  bool update_path = false;
  std::vector<QPointF> path_copy;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (map_rx_once_) {
      const double dt = std::chrono::duration<double>(now - last_map_rx_).count();
      if (dt <= kMapTimeoutSec) {
        map_ok = true;
        res = map_resolution_;
        ox = map_origin_x_;
        oy = map_origin_y_;
        w = map_width_;
        h = map_height_;
        if (map_dirty_) {
          update_map_img = true;
          img = pending_map_image_;
          map_dirty_ = false;
        }
      }
    }

    if (path_dirty_) {
      update_path = true;
      path_copy = pending_path_;
      path_dirty_ = false;
    }
  }

  if (!map_ok) {
    map_canvas_->setMapData(QImage(), 0.05, 0.0, 0.0, false);
    map_info_label_->setText("Mapa: No Data (/map)");
    map_info_label_->setStyleSheet("color: #757575; font-size: 11px;");
    save_map_btn_->setEnabled(false);
  } else {
    if (update_map_img) {
      map_canvas_->setMapData(img, res, ox, oy, true);
    }
    map_info_label_->setText(
      QString("Mapa: %1 x %2 m (%3 px, %4 m/px)")
        .arg(w * res, 0, 'f', 1)
        .arg(h * res, 0, 'f', 1)
        .arg(w)
        .arg(res, 0, 'f', 2));
    map_info_label_->setStyleSheet("color: #1b5e20; font-weight: bold; font-size: 11px;");
    if (!is_saving_.load()) {
      save_map_btn_->setEnabled(true);
    }
  }

  if (update_path) {
    map_canvas_->setGlobalPath(path_copy);
  }

  // Consultar pose actual del robot en el frame "map" mediante TF
  bool tf_ok = false;
  double rx = 0.0, ry = 0.0, ryaw = 0.0;
  if (tf_buffer_) {
    try {
      const auto tf_msg = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      rx = tf_msg.transform.translation.x;
      ry = tf_msg.transform.translation.y;
      const double qx = tf_msg.transform.rotation.x;
      const double qy = tf_msg.transform.rotation.y;
      const double qz = tf_msg.transform.rotation.z;
      const double qw = tf_msg.transform.rotation.w;
      ryaw = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));
      tf_ok = true;
    } catch (const tf2::TransformException &) {
      tf_ok = false;
    }
  }

  map_canvas_->setRobotPose(rx, ry, ryaw, tf_ok);
  if (tf_ok) {
    pose_label_->setText(
      QString("Pose (map): X: %1 m  |  Y: %2 m  |  Yaw: %3°")
        .arg(rx, 0, 'f', 2)
        .arg(ry, 0, 'f', 2)
        .arg(ryaw * kRadToDeg, 0, 'f', 1));
    pose_label_->setStyleSheet("color: #1565c0; font-weight: bold; font-size: 11px;");
  } else {
    pose_label_->setText("Pose (map): No Data (TF map->base_link)");
    pose_label_->setStyleSheet("color: #757575; font-size: 11px;");
  }
}

void SlamMapWidget::onGoalSelected(double x, double y, double yaw)
{
  if (!node_ || !goal_pub_) {
    return;
  }

  geometry_msgs::msg::PoseStamped goal;
  goal.header.stamp = node_->now();
  goal.header.frame_id = "map";
  goal.pose.position.x = x;
  goal.pose.position.y = y;
  goal.pose.position.z = 0.0;
  goal.pose.orientation.x = 0.0;
  goal.pose.orientation.y = 0.0;
  goal.pose.orientation.z = std::sin(yaw * 0.5);
  goal.pose.orientation.w = std::cos(yaw * 0.5);

  goal_pub_->publish(goal);

  save_status_label_->setText(
    QString("Meta 2D enviada -> X: %1 m, Y: %2 m, Yaw: %3°")
      .arg(x, 0, 'f', 2)
      .arg(y, 0, 'f', 2)
      .arg(yaw * kRadToDeg, 0, 'f', 0));
  save_status_label_->setStyleSheet("color: #1565c0; font-weight: bold; font-size: 10px;");
}

void SlamMapWidget::onSaveMapClicked()
{
  if (is_saving_.exchange(true)) {
    return;
  }

  QString raw_name = map_name_edit_->text().trimmed();
  if (raw_name.isEmpty()) {
    raw_name = "rosbot_map";
  }

  // Sanitizar nombre base
  QString safe_name;
  for (const QChar & c : raw_name) {
    if (c.isLetterOrNumber() || c == '_' || c == '-') {
      safe_name.append(c);
    }
  }
  if (safe_name.isEmpty()) {
    safe_name = "rosbot_map";
  }

  const QString maps_root = QDir::homePath() + "/carpeta_compartida/husarion_ws/maps";
  QDir().mkpath(maps_root);

  // Buscar subcarpeta libre: <safe_name>, <safe_name>_1, <safe_name>_2, ...
  QString final_name = safe_name;
  QString target_dir = maps_root + "/" + final_name;
  int suffix = 1;
  while (QFileInfo::exists(target_dir)) {
    final_name = QString("%1_%2").arg(safe_name).arg(suffix++);
    target_dir = maps_root + "/" + final_name;
  }

  QDir().mkpath(target_dir);
  const std::string base_path = (target_dir + "/" + final_name).toStdString();

  save_map_btn_->setEnabled(false);
  save_status_label_->setText(
    QString("Guardando en maps/%1/%1 ...").arg(final_name));
  save_status_label_->setStyleSheet("color: #ef6c00; font-weight: bold; font-size: 10px;");

  std::thread([this, base_path, final_name]() {
    const std::string cmd_nav2 =
      "ros2 run nav2_map_server map_saver_cli -f \"" + base_path + "\" >/dev/null 2>&1";
    const int ret_nav2 = std::system(cmd_nav2.c_str());

    const std::string cmd_slam =
      "ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "
      "\"{filename: '" + base_path + "'}\" >/dev/null 2>&1";
    const int ret_slam = std::system(cmd_slam.c_str());
    (void)ret_slam;

    QMetaObject::invokeMethod(
      this,
      [this, ret_nav2, final_name]() {
        is_saving_.store(false);
        save_map_btn_->setEnabled(true);
        if (ret_nav2 == 0) {
          save_status_label_->setText(
            QString("Guardado en maps/%1/%1 (.yaml / .pgm / .posegraph)").arg(final_name));
          save_status_label_->setStyleSheet("color: #2e7d32; font-weight: bold; font-size: 10px;");
        } else {
          save_status_label_->setText(
            QString("Error al guardar en maps/%1 (¿map_saver_cli disponible?)").arg(final_name));
          save_status_label_->setStyleSheet("color: #c62828; font-weight: bold; font-size: 10px;");
        }
      },
      Qt::QueuedConnection);
  }).detach();
}

}  // namespace rosbot_rviz_panel

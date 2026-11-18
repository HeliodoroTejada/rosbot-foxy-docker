#include "rosbot_rviz_panel/diagnostics_dwb_widget.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include <QHeaderView>
#include <QVBoxLayout>

namespace rosbot_rviz_panel
{

namespace
{
constexpr double kTopicTimeoutSec = 2.5;
constexpr double kCloudTimeoutSec = 3.5;
constexpr size_t kMaxRateSamples = 30;
constexpr size_t kMaxDelaySamples = 40;
constexpr double kCloudTargetMBps = 6.5;  // Presupuesto ~6.14 MB/s (pixel_stride=2, 5 Hz)
}  // namespace

DiagnosticsDwbWidget::DiagnosticsDwbWidget(QWidget * parent)
: QWidget(parent)
{
  setupUi();

  refresh_timer_ = new QTimer(this);
  refresh_timer_->setInterval(300);
  connect(refresh_timer_, &QTimer::timeout, this, &DiagnosticsDwbWidget::onRefreshTimerTick);
}

void DiagnosticsDwbWidget::setupUi()
{
  auto * root_layout = new QVBoxLayout(this);
  root_layout->setContentsMargins(4, 4, 4, 4);
  root_layout->setSpacing(8);

  // 1. Grupo Monitor de Latencias y Ancho de Banda
  topics_group_ = new QGroupBox("Monitor de Latencias y Caudal (Watchdog)", this);
  auto * topics_layout = new QVBoxLayout(topics_group_);
  topics_layout->setContentsMargins(6, 6, 6, 6);
  topics_layout->setSpacing(6);

  topics_table_ = new QTableWidget(4, 4, topics_group_);
  topics_table_->setHorizontalHeaderLabels({"Topico", "Frec.", "Desfase / Tendencia", "Datos / Red"});
  topics_table_->verticalHeader()->setVisible(false);
  topics_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  topics_table_->setSelectionMode(QAbstractItemView::NoSelection);
  topics_table_->setFocusPolicy(Qt::NoFocus);
  topics_table_->setAlternatingRowColors(true);
  topics_table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  topics_table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  topics_table_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Stretch);
  topics_table_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
  topics_table_->setMinimumHeight(148);

  for (int r = 0; r < 4; ++r) {
    topics_table_->setRowHeight(r, 28);
    for (int c = 0; c < 4; ++c) {
      auto * item = new QTableWidgetItem("-");
      item->setTextAlignment(c == 0 ? (Qt::AlignLeft | Qt::AlignVCenter) : Qt::AlignCenter);
      topics_table_->setItem(r, c, item);
    }
  }

  topics_layout->addWidget(topics_table_);

  cloud_budget_label_ = new QLabel("Nube 3D (/camera/points): No Data", topics_group_);
  cloud_budget_label_->setStyleSheet("color: #757575; font-size: 11px;");
  topics_layout->addWidget(cloud_budget_label_);

  root_layout->addWidget(topics_group_);

  // 2. Grupo Telemetria del Controlador Local DWB Parcheado (/marker)
  dwb_group_ = new QGroupBox("Controlador Local DWB Parcheado (/marker)", this);
  auto * dwb_layout = new QVBoxLayout(dwb_group_);
  dwb_layout->setContentsMargins(8, 8, 8, 8);
  dwb_layout->setSpacing(5);

  dwb_status_label_ = new QLabel("Estado DWB: No Data (/marker)", dwb_group_);
  dwb_status_label_->setAlignment(Qt::AlignCenter);
  dwb_status_label_->setStyleSheet(
    "background-color: #e0e0e0; color: #616161; border: 1px solid #bdbdbd;"
    "border-radius: 4px; padding: 5px; font-weight: bold; font-size: 11px;");

  dwb_candidates_label_ = new QLabel("Trayectorias candidatas evaluadas: No Data", dwb_group_);
  dwb_candidates_label_->setStyleSheet("color: #757575; font-size: 11px;");

  dwb_plan_label_ = new QLabel("Plan local (/local_plan): No Data", dwb_group_);
  dwb_plan_label_->setStyleSheet("color: #757575; font-size: 11px;");

  dwb_layout->addWidget(dwb_status_label_);
  dwb_layout->addWidget(dwb_candidates_label_);
  dwb_layout->addWidget(dwb_plan_label_);

  root_layout->addWidget(dwb_group_);
  root_layout->addStretch();

  setLayout(root_layout);
}

void DiagnosticsDwbWidget::initialize(const rclcpp::Node::SharedPtr & node)
{
  node_ = node;
  if (!node_) {
    return;
  }

  if (node_->has_parameter("use_sim_time")) {
    use_sim_time_ = node_->get_parameter("use_sim_time").as_bool();
  }

  auto sensor_qos = rclcpp::SensorDataQoS();

  pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
    "/pose", sensor_qos,
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      recordSample(pose_stats_, msg->header.stamp, sizeof(geometry_msgs::msg::PoseStamped), 0);
    });

  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", sensor_qos,
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      recordSample(odom_stats_, msg->header.stamp, sizeof(nav_msgs::msg::Odometry), 0);
    });

  scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", sensor_qos,
    [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
      const size_t bytes = msg->ranges.size() * sizeof(float) + msg->intensities.size() * sizeof(float);
      std::lock_guard<std::mutex> lock(data_mutex_);
      recordSample(scan_stats_, msg->header.stamp, bytes, msg->ranges.size());
    });

  cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/camera/points", sensor_qos,
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      const size_t pts = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
      std::lock_guard<std::mutex> lock(data_mutex_);
      recordSample(cloud_stats_, msg->header.stamp, msg->data.size(), pts);
    });

  dwb_marker_sub_ = node_->create_subscription<visualization_msgs::msg::MarkerArray>(
    "/marker", rclcpp::QoS(10),
    [this](const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
      builtin_interfaces::msg::Time stamp;
      if (!msg->markers.empty()) {
        stamp = msg->markers.front().header.stamp;
      }
      std::lock_guard<std::mutex> lock(data_mutex_);
      recordSample(dwb_stats_, stamp, 0, msg->markers.size());
    });

  local_plan_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
    "/local_plan", rclcpp::QoS(10),
    [this](const nav_msgs::msg::Path::SharedPtr msg) {
      double length_m = 0.0;
      for (size_t i = 1; i < msg->poses.size(); ++i) {
        const double dx = msg->poses[i].pose.position.x - msg->poses[i - 1].pose.position.x;
        const double dy = msg->poses[i].pose.position.y - msg->poses[i - 1].pose.position.y;
        length_m += std::hypot(dx, dy);
      }
      std::lock_guard<std::mutex> lock(data_mutex_);
      local_plan_rx_once_ = true;
      last_local_plan_rx_ = std::chrono::steady_clock::now();
      local_plan_poses_ = msg->poses.size();
      local_plan_length_m_ = length_m;
    });

  refresh_timer_->start();
}

void DiagnosticsDwbWidget::recordSample(
  TopicStats & stats, const builtin_interfaces::msg::Time & stamp,
  size_t payload_bytes, size_t extra_count)
{
  const auto now_steady = std::chrono::steady_clock::now();
  stats.rx_once = true;
  stats.last_rx = now_steady;
  stats.last_bytes = payload_bytes;
  stats.extra_count = extra_count;

  stats.rx_times.push_back(now_steady);
  if (stats.rx_times.size() > kMaxRateSamples) {
    stats.rx_times.pop_front();
  }

  if (node_ && (stamp.sec != 0 || stamp.nanosec != 0)) {
    const rclcpp::Time now_ros = node_->now();
    const rclcpp::Time msg_ros(stamp, node_->get_clock()->get_clock_type());
    const double delay_ms = (now_ros - msg_ros).seconds() * 1000.0;

    if (std::isfinite(delay_ms) && delay_ms >= -500.0 && delay_ms <= 60000.0) {
      stats.last_delay_ms = std::max(0.0, delay_ms);
      stats.delay_ms_history.push_back(stats.last_delay_ms);
      if (stats.delay_ms_history.size() > kMaxDelaySamples) {
        stats.delay_ms_history.pop_front();
      }
      if (stats.baseline_delay_ms < 0.0 && stats.delay_ms_history.size() >= 10) {
        const double sum = std::accumulate(
          stats.delay_ms_history.begin(), stats.delay_ms_history.end(), 0.0);
        stats.baseline_delay_ms = sum / static_cast<double>(stats.delay_ms_history.size());
      }
    }
  }
}

void DiagnosticsDwbWidget::updateTopicRow(
  int row, const QString & topic_name, const TopicStats & stats, bool ok, bool is_cloud)
{
  topics_table_->item(row, 0)->setText(topic_name);

  if (!ok) {
    if (topic_name == "/pose" && use_sim_time_) {
      topics_table_->item(row, 1)->setText("N/A (Sim)");
      topics_table_->item(row, 2)->setText("Solo robot real (usa /odom)");
      topics_table_->item(row, 3)->setText("-");
    } else {
      topics_table_->item(row, 1)->setText("No Data");
      topics_table_->item(row, 2)->setText("Sin mensajes");
      topics_table_->item(row, 3)->setText("-");
    }
    for (int c = 0; c < 4; ++c) {
      topics_table_->item(row, c)->setForeground(QColor("#757575"));
      topics_table_->item(row, c)->setBackground(QColor("#f5f5f5"));
    }
    return;
  }

  // Frecuencia (Hz)
  double hz = 0.0;
  if (stats.rx_times.size() >= 2) {
    const double span =
      std::chrono::duration<double>(stats.rx_times.back() - stats.rx_times.front()).count();
    if (span > 1e-4) {
      hz = static_cast<double>(stats.rx_times.size() - 1) / span;
    }
  }
  topics_table_->item(row, 1)->setText(QString("%1 Hz").arg(hz, 0, 'f', 1));

  // Desfase (ms) + Tendencia
  QString trend_str = "Estable";
  QColor delay_bg = QColor("#e8f5e9");
  QColor delay_fg = QColor("#1b5e20");

  if (stats.delay_ms_history.empty()) {
    topics_table_->item(row, 2)->setText("Sin stamp");
  } else {
    const double avg_recent = std::accumulate(
      stats.delay_ms_history.begin(), stats.delay_ms_history.end(), 0.0) /
      static_cast<double>(stats.delay_ms_history.size());

    if (stats.baseline_delay_ms >= 0.0 && (avg_recent - stats.baseline_delay_ms) > 35.0) {
      trend_str = "Subiendo ↑";
      delay_bg = QColor("#fff8e1");
      delay_fg = QColor("#e65100");
    }
    if (avg_recent > 150.0) {
      trend_str = "Desfase alto";
      delay_bg = QColor("#ffebee");
      delay_fg = QColor("#b71c1c");
    }

    topics_table_->item(row, 2)->setText(
      QString("%1 ms (%2)").arg(avg_recent, 0, 'f', 1).arg(trend_str));
  }

  // Datos / Ancho de banda
  if (is_cloud) {
    const double mbps =
      (static_cast<double>(stats.last_bytes) * hz) / (1024.0 * 1024.0);
    topics_table_->item(row, 3)->setText(QString("%1 MB/s").arg(mbps, 0, 'f', 2));
  } else if (stats.extra_count > 0) {
    topics_table_->item(row, 3)->setText(QString("%1 haz").arg(stats.extra_count));
  } else {
    const double kbps = (static_cast<double>(stats.last_bytes) * hz) / 1024.0;
    topics_table_->item(row, 3)->setText(QString("%1 KB/s").arg(kbps, 0, 'f', 1));
  }

  for (int c = 0; c < 4; ++c) {
    topics_table_->item(row, c)->setForeground(c == 2 ? delay_fg : QColor("#111111"));
    topics_table_->item(row, c)->setBackground(c == 2 ? delay_bg : QColor("#ffffff"));
  }
}

void DiagnosticsDwbWidget::onRefreshTimerTick()
{
  const auto now = std::chrono::steady_clock::now();

  TopicStats pose_cp, odom_cp, scan_cp, cloud_cp, dwb_cp;
  bool pose_ok = false, odom_ok = false, scan_ok = false, cloud_ok = false, dwb_ok = false;

  bool plan_ok = false;
  size_t plan_poses = 0;
  double plan_len = 0.0;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    auto is_alive = [&](const TopicStats & s, double timeout_s) -> bool {
      if (!s.rx_once) {
        return false;
      }
      return std::chrono::duration<double>(now - s.last_rx).count() <= timeout_s;
    };

    pose_ok = is_alive(pose_stats_, kTopicTimeoutSec);
    odom_ok = is_alive(odom_stats_, kTopicTimeoutSec);
    scan_ok = is_alive(scan_stats_, kTopicTimeoutSec);
    cloud_ok = is_alive(cloud_stats_, kCloudTimeoutSec);
    dwb_ok = is_alive(dwb_stats_, kTopicTimeoutSec);

    pose_cp = pose_stats_;
    odom_cp = odom_stats_;
    scan_cp = scan_stats_;
    cloud_cp = cloud_stats_;
    dwb_cp = dwb_stats_;

    if (local_plan_rx_once_) {
      const double dt = std::chrono::duration<double>(now - last_local_plan_rx_).count();
      if (dt <= kTopicTimeoutSec) {
        plan_ok = true;
        plan_poses = local_plan_poses_;
        plan_len = local_plan_length_m_;
      }
    }
  }

  updateTopicRow(0, "/pose", pose_cp, pose_ok, false);
  updateTopicRow(1, "/odom", odom_cp, odom_ok, false);
  updateTopicRow(2, "/scan", scan_cp, scan_ok, false);
  updateTopicRow(3, "/camera/points", cloud_cp, cloud_ok, true);

  // Resumen especifico de la nube 3D de la Astra
  if (!cloud_ok) {
    cloud_budget_label_->setText("Nube 3D (/camera/points): No Data (Camara apagada o sin suscriptores)");
    cloud_budget_label_->setStyleSheet("color: #757575; font-size: 11px;");
  } else {
    double cloud_hz = 0.0;
    if (cloud_cp.rx_times.size() >= 2) {
      const double span =
        std::chrono::duration<double>(cloud_cp.rx_times.back() - cloud_cp.rx_times.front()).count();
      if (span > 1e-4) {
        cloud_hz = static_cast<double>(cloud_cp.rx_times.size() - 1) / span;
      }
    }
    const double mbps = (static_cast<double>(cloud_cp.last_bytes) * cloud_hz) / (1024.0 * 1024.0);
    const bool over_budget = mbps > kCloudTargetMBps;
    cloud_budget_label_->setText(
      QString("Nube 3D Astra: %1 pts/nube  |  Caudal: %2 MB/s (%3)")
        .arg(cloud_cp.extra_count)
        .arg(mbps, 0, 'f', 2)
        .arg(over_budget ? "AVISO: Supera limite 6.5 MB/s" : "Dentro de presupuesto Wi-Fi"));
    cloud_budget_label_->setStyleSheet(
      over_budget
        ? "color: #c62828; font-weight: bold; font-size: 11px;"
        : "color: #1b5e20; font-weight: bold; font-size: 11px;");
  }

  // Telemetria del DWB Parcheado (/marker)
  if (dwb_ok) {
    double dwb_hz = 0.0;
    if (dwb_cp.rx_times.size() >= 2) {
      const double span =
        std::chrono::duration<double>(dwb_cp.rx_times.back() - dwb_cp.rx_times.front()).count();
      if (span > 1e-4) {
        dwb_hz = static_cast<double>(dwb_cp.rx_times.size() - 1) / span;
      }
    }
    dwb_status_label_->setText(
      QString("DWB Parcheado ACTIVO  |  Frecuencia: %1 Hz").arg(dwb_hz, 0, 'f', 1));
    dwb_status_label_->setStyleSheet(
      "background-color: #e8f5e9; color: #1b5e20; border: 2px solid #4caf50;"
      "border-radius: 4px; padding: 5px; font-weight: bold; font-size: 11px;");
    dwb_candidates_label_->setText(
      QString("Marcadores publicados en /marker: %1 trayectorias").arg(dwb_cp.extra_count));
    dwb_candidates_label_->setStyleSheet("color: #1565c0; font-weight: bold; font-size: 11px;");
  } else if (plan_ok) {
    dwb_status_label_->setText("DWB Navegando | Sin /marker (dwb_core sin compilar o desactivado)");
    dwb_status_label_->setStyleSheet(
      "background-color: #fff8e1; color: #e65100; border: 2px solid #ffb300;"
      "border-radius: 4px; padding: 5px; font-weight: bold; font-size: 11px;");
    dwb_candidates_label_->setText(
      "Trayectorias candidatas: No Data (requiere publish_trajectories: true y dwb_core compilado)");
    dwb_candidates_label_->setStyleSheet("color: #e65100; font-size: 11px;");
  } else {
    dwb_status_label_->setText("Estado DWB (/marker): No Data (Nav2 sin meta activa)");
    dwb_status_label_->setStyleSheet(
      "background-color: #e0e0e0; color: #616161; border: 1px solid #bdbdbd;"
      "border-radius: 4px; padding: 5px; font-weight: bold; font-size: 11px;");
    dwb_candidates_label_->setText("Trayectorias candidatas evaluadas: No Data");
    dwb_candidates_label_->setStyleSheet("color: #757575; font-size: 11px;");
  }

  if (!plan_ok) {
    dwb_plan_label_->setText("Plan local (/local_plan): No Data");
    dwb_plan_label_->setStyleSheet("color: #757575; font-size: 11px;");
  } else {
    dwb_plan_label_->setText(
      QString("Plan local (/local_plan): %1 puntos  |  Horizonte: %2 m")
        .arg(plan_poses)
        .arg(plan_len, 0, 'f', 2));
    dwb_plan_label_->setStyleSheet("color: #111111; font-weight: bold; font-size: 11px;");
  }
}

}  // namespace rosbot_rviz_panel

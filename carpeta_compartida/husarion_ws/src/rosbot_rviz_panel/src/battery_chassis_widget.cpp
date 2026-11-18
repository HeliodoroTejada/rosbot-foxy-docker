#include "rosbot_rviz_panel/battery_chassis_widget.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

#include <QGridLayout>
#include <QHBoxLayout>
#include <QVBoxLayout>

namespace rosbot_rviz_panel
{

namespace
{
constexpr double kBatteryTimeoutSec = 3.0;
constexpr double kSensorTimeoutSec = 1.5;

// Rango tipico bateria Li-Ion 3S del ROSbot 2 PRO
constexpr double kBattEmptyVolt = 9.6;
constexpr double kBattFullVolt = 12.6;
constexpr double kBattWarnVolt = 11.1;
constexpr double kBattCritVolt = 10.2;

// Umbrales semaforo de proximidad (/range)
constexpr double kRangeRedMeters = 0.25;    // < 0.25 m -> Rojo (inminente)
constexpr double kRangeAmberMeters = 0.60;  // 0.25 - 0.60 m -> Ambar (en rango)
                                            // >= 0.60 m -> Verde (despejado)

constexpr double kTiltWarnDeg = 15.0;
constexpr double kRadToDeg = 57.29577951308232;
}  // namespace

BatteryChassisWidget::BatteryChassisWidget(QWidget * parent)
: QWidget(parent)
{
  setupUi();

  watchdog_timer_ = new QTimer(this);
  watchdog_timer_->setInterval(250);
  connect(watchdog_timer_, &QTimer::timeout, this, &BatteryChassisWidget::onWatchdogTimerTick);

  // Arranca en modo seguro No Data hasta recibir lecturas reales
  applyBatteryNoDataStyle();
  applyRangeNoDataStyle();
  applyImuNoDataStyle();
}

void BatteryChassisWidget::setupUi()
{
  auto * root_layout = new QVBoxLayout(this);
  root_layout->setContentsMargins(4, 4, 4, 4);
  root_layout->setSpacing(8);

  // 1. Grupo Salud de Bateria (/battery)
  battery_group_ = new QGroupBox("Salud de Bateria (/battery)", this);
  auto * batt_layout = new QVBoxLayout(battery_group_);
  batt_layout->setContentsMargins(8, 8, 8, 8);
  batt_layout->setSpacing(5);

  battery_bar_ = new QProgressBar(battery_group_);
  battery_bar_->setRange(0, 100);
  battery_bar_->setValue(0);
  battery_bar_->setTextVisible(true);
  battery_bar_->setMinimumHeight(22);
  batt_layout->addWidget(battery_bar_);

  auto * batt_info_row = new QHBoxLayout();
  battery_voltage_label_ = new QLabel("Voltaje: --.- V", battery_group_);
  battery_status_label_ = new QLabel("No Data (/battery)", battery_group_);
  battery_status_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  batt_info_row->addWidget(battery_voltage_label_);
  batt_info_row->addWidget(battery_status_label_);
  batt_layout->addLayout(batt_info_row);

  root_layout->addWidget(battery_group_);

  // 2. Grupo 4 Sensores de Proximidad (/range) en cuadricula 2x2 (vista superior)
  range_group_ = new QGroupBox("Sensores de Proximidad (/range)", this);
  auto * range_grid = new QGridLayout(range_group_);
  range_grid->setContentsMargins(8, 8, 8, 8);
  range_grid->setSpacing(6);

  range_fl_label_ = new QLabel(range_group_);
  range_fr_label_ = new QLabel(range_group_);
  range_rl_label_ = new QLabel(range_group_);
  range_rr_label_ = new QLabel(range_group_);

  for (auto * lbl : {range_fl_label_, range_fr_label_, range_rl_label_, range_rr_label_}) {
    lbl->setAlignment(Qt::AlignCenter);
    lbl->setMinimumHeight(40);
  }

  range_grid->addWidget(range_fl_label_, 0, 0);
  range_grid->addWidget(range_fr_label_, 0, 1);
  range_grid->addWidget(range_rl_label_, 1, 0);
  range_grid->addWidget(range_rr_label_, 1, 1);

  root_layout->addWidget(range_group_);

  // 3. Grupo Estabilidad e Inclinacion (/imu)
  imu_group_ = new QGroupBox("Inclinacion y Giroscopio (/imu)", this);
  auto * imu_layout = new QVBoxLayout(imu_group_);
  imu_layout->setContentsMargins(8, 8, 8, 8);
  imu_layout->setSpacing(4);

  imu_attitude_label_ = new QLabel("No Data (/imu)", imu_group_);
  imu_attitude_label_->setAlignment(Qt::AlignCenter);
  imu_gyro_label_ = new QLabel("Vel. Angular Z: -- rad/s", imu_group_);
  imu_gyro_label_->setAlignment(Qt::AlignCenter);

  imu_layout->addWidget(imu_attitude_label_);
  imu_layout->addWidget(imu_gyro_label_);

  root_layout->addWidget(imu_group_);
  root_layout->addStretch();

  setLayout(root_layout);
}

void BatteryChassisWidget::initialize(const rclcpp::Node::SharedPtr & node)
{
  node_ = node;
  if (!node_) {
    return;
  }

  auto sensor_qos = rclcpp::SensorDataQoS();

  battery_sub_ = node_->create_subscription<sensor_msgs::msg::BatteryState>(
    "/battery", sensor_qos,
    [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data_mutex_);
      battery_rx_once_ = true;
      last_battery_rx_ = std::chrono::steady_clock::now();
      battery_voltage_ = static_cast<double>(msg->voltage);
      battery_percentage_ = static_cast<double>(msg->percentage);
      battery_status_ = msg->power_supply_status;
    });

  range_sub_ = node_->create_subscription<sensor_msgs::msg::Range>(
    "/range", sensor_qos,
    [this](const sensor_msgs::msg::Range::SharedPtr msg) {
      std::string fid = msg->header.frame_id;
      std::transform(
        fid.begin(), fid.end(), fid.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

      std::lock_guard<std::mutex> lock(data_mutex_);
      RangeChannel * target = nullptr;
      if (fid.find("front_left") != std::string::npos || fid.find("_fl") != std::string::npos || fid == "fl") {
        target = &range_fl_;
      } else if (fid.find("front_right") != std::string::npos || fid.find("_fr") != std::string::npos || fid == "fr") {
        target = &range_fr_;
      } else if (fid.find("rear_left") != std::string::npos || fid.find("_rl") != std::string::npos || fid == "rl") {
        target = &range_rl_;
      } else if (fid.find("rear_right") != std::string::npos || fid.find("_rr") != std::string::npos || fid == "rr") {
        target = &range_rr_;
      }

      if (!target) {
        return;
      }

      target->rx_once = true;
      target->last_rx = std::chrono::steady_clock::now();
      target->range = static_cast<double>(msg->range);
      target->min_range = static_cast<double>(msg->min_range);
      target->max_range = static_cast<double>(msg->max_range);
    });

  imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
    "/imu", sensor_qos,
    [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
      const double x = msg->orientation.x;
      const double y = msg->orientation.y;
      const double z = msg->orientation.z;
      const double w = msg->orientation.w;

      double roll = 0.0;
      double pitch = 0.0;
      const double norm_sq = x * x + y * y + z * z + w * w;
      if (norm_sq > 1e-6) {
        const double sinr_cosp = 2.0 * (w * x + y * z);
        const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
        roll = std::atan2(sinr_cosp, cosr_cosp) * kRadToDeg;

        const double sinp = 2.0 * (w * y - z * x);
        if (std::abs(sinp) >= 1.0) {
          pitch = std::copysign(90.0, sinp);
        } else {
          pitch = std::asin(sinp) * kRadToDeg;
        }
      }

      std::lock_guard<std::mutex> lock(data_mutex_);
      imu_rx_once_ = true;
      last_imu_rx_ = std::chrono::steady_clock::now();
      roll_deg_ = roll;
      pitch_deg_ = pitch;
      yaw_rate_ = msg->angular_velocity.z;
    });

  watchdog_timer_->start();
}

void BatteryChassisWidget::updateRangeCard(
  QLabel * label, const QString & title, const RangeChannel & ch, bool ok)
{
  if (!ok) {
    label->setText(QString("%1\nNo Data").arg(title));
    label->setStyleSheet(
      "background-color: #e0e0e0; color: #616161; border: 1px solid #bdbdbd;"
      "border-radius: 5px; padding: 4px; font-weight: bold; font-size: 11px;");
    return;
  }

  const double max_r = (ch.max_range > 0.0) ? ch.max_range : 2.0;
  const double min_r = (ch.min_range > 0.0) ? ch.min_range : 0.03;

  // Fuera de alcance -> Verde despejado
  if (std::isinf(ch.range) || ch.range >= max_r - 1e-3 || ch.range >= kRangeAmberMeters) {
    const QString dist_str = (std::isinf(ch.range) || ch.range >= max_r - 1e-3)
      ? QString("> %1 m (Despejado)").arg(max_r, 0, 'f', 1)
      : QString("%1 m (Despejado)").arg(ch.range, 0, 'f', 2);

    label->setText(QString("%1\n%2").arg(title, dist_str));
    label->setStyleSheet(
      "background-color: #e8f5e9; color: #1b5e20; border: 2px solid #4caf50;"
      "border-radius: 5px; padding: 4px; font-weight: bold; font-size: 11px;");
  } else if (ch.range >= kRangeRedMeters) {
    // Entre 0.25 m y 0.60 m -> Ambar (objeto en rango)
    label->setText(
      QString("%1\n%2 m (En rango)").arg(title).arg(ch.range, 0, 'f', 2));
    label->setStyleSheet(
      "background-color: #fff8e1; color: #e65100; border: 2px solid #ffb300;"
      "border-radius: 5px; padding: 4px; font-weight: bold; font-size: 11px;");
  } else {
    // < 0.25 m -> Rojo (inminente)
    const double shown_r = std::max(ch.range, min_r);
    label->setText(
      QString("%1\n%2 m (¡INMINENTE!)").arg(title).arg(shown_r, 0, 'f', 2));
    label->setStyleSheet(
      "background-color: #ffebee; color: #b71c1c; border: 2px solid #e53935;"
      "border-radius: 5px; padding: 4px; font-weight: bold; font-size: 11px;");
  }
}

void BatteryChassisWidget::onWatchdogTimerTick()
{
  const auto now = std::chrono::steady_clock::now();

  bool batt_ok = false;
  double batt_v = 0.0;
  double batt_pct_raw = -1.0;
  uint8_t batt_status = 0;

  RangeChannel fl, fr, rl, rr;
  bool fl_ok = false, fr_ok = false, rl_ok = false, rr_ok = false;

  bool imu_ok = false;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw_rate = 0.0;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    if (battery_rx_once_) {
      const double dt = std::chrono::duration<double>(now - last_battery_rx_).count();
      if (dt <= kBatteryTimeoutSec) {
        batt_ok = true;
        batt_v = battery_voltage_;
        batt_pct_raw = battery_percentage_;
        batt_status = battery_status_;
      }
    }

    auto check_range = [&](const RangeChannel & src, RangeChannel & dst) -> bool {
      if (!src.rx_once) {
        return false;
      }
      const double dt = std::chrono::duration<double>(now - src.last_rx).count();
      if (dt > kSensorTimeoutSec) {
        return false;
      }
      dst = src;
      return true;
    };

    fl_ok = check_range(range_fl_, fl);
    fr_ok = check_range(range_fr_, fr);
    rl_ok = check_range(range_rl_, rl);
    rr_ok = check_range(range_rr_, rr);

    if (imu_rx_once_) {
      const double dt = std::chrono::duration<double>(now - last_imu_rx_).count();
      if (dt <= kSensorTimeoutSec) {
        imu_ok = true;
        roll = roll_deg_;
        pitch = pitch_deg_;
        yaw_rate = yaw_rate_;
      }
    }
  }

  // 1. Actualizar UI de Bateria
  if (!batt_ok) {
    applyBatteryNoDataStyle();
  } else {
    int pct = 0;
    if (!std::isnan(batt_pct_raw) && batt_pct_raw > 0.0 && batt_pct_raw <= 1.0) {
      pct = static_cast<int>(std::round(batt_pct_raw * 100.0));
    } else if (!std::isnan(batt_pct_raw) && batt_pct_raw > 1.0 && batt_pct_raw <= 100.0) {
      pct = static_cast<int>(std::round(batt_pct_raw));
    } else {
      const double ratio = (batt_v - kBattEmptyVolt) / (kBattFullVolt - kBattEmptyVolt);
      pct = static_cast<int>(std::round(std::max(0.0, std::min(1.0, ratio)) * 100.0));
    }
    applyBatteryActiveStyle(batt_v, pct, batt_status);
  }

  // 2. Actualizar UI de los 4 Sensores de Proximidad (/range)
  const bool any_range_ok = (fl_ok || fr_ok || rl_ok || rr_ok);
  if (!any_range_ok) {
    applyRangeNoDataStyle();
  } else {
    range_group_->setStyleSheet("");
    updateRangeCard(range_fl_label_, "FL (Del. Izq)", fl, fl_ok);
    updateRangeCard(range_fr_label_, "FR (Del. Der)", fr, fr_ok);
    updateRangeCard(range_rl_label_, "RL (Tras. Izq)", rl, rl_ok);
    updateRangeCard(range_rr_label_, "RR (Tras. Der)", rr, rr_ok);
  }

  // 3. Actualizar UI de IMU (/imu)
  if (!imu_ok) {
    applyImuNoDataStyle();
  } else {
    imu_group_->setStyleSheet("");
    const bool tilted = (std::abs(roll) > kTiltWarnDeg || std::abs(pitch) > kTiltWarnDeg);
    imu_attitude_label_->setText(
      QString("Roll: %1°  |  Pitch: %2°  %3")
        .arg(roll, 0, 'f', 1)
        .arg(pitch, 0, 'f', 1)
        .arg(tilted ? "[¡INCLINACION ALTA!]" : "[NIVELADO]"));

    if (tilted) {
      imu_attitude_label_->setStyleSheet(
        "background-color: #ffebee; color: #b71c1c; border: 1px solid #ef9a9a;"
        "border-radius: 4px; padding: 4px; font-weight: bold; font-size: 11px;");
    } else {
      imu_attitude_label_->setStyleSheet(
        "background-color: #e8f5e9; color: #1b5e20; border: 1px solid #a5d6a7;"
        "border-radius: 4px; padding: 4px; font-weight: bold; font-size: 11px;");
    }

    imu_gyro_label_->setText(QString("Vel. Angular Z (Giro): %1 rad/s").arg(yaw_rate, 0, 'f', 2));
    imu_gyro_label_->setStyleSheet("color: #333333; font-size: 11px;");
  }
}

void BatteryChassisWidget::applyBatteryNoDataStyle()
{
  battery_group_->setStyleSheet(
    "QGroupBox { color: #757575; border: 1px solid #bdbdbd; border-radius: 4px; margin-top: 6px; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }");

  battery_bar_->setEnabled(false);
  battery_bar_->setValue(0);
  battery_bar_->setFormat("No Data (/battery)");
  battery_bar_->setStyleSheet(
    "QProgressBar {"
    "  border: 1px solid #bdbdbd; border-radius: 4px; text-align: center;"
    "  background-color: #e0e0e0; color: #616161; font-weight: bold;"
    "}");

  battery_voltage_label_->setText("Voltaje: No Data");
  battery_voltage_label_->setStyleSheet("color: #757575; font-size: 11px;");
  battery_status_label_->setText("Sin telemetria (Simulacion / Desconectado)");
  battery_status_label_->setStyleSheet("color: #757575; font-style: italic; font-size: 11px;");
}

void BatteryChassisWidget::applyBatteryActiveStyle(double voltage, int percent, uint8_t status)
{
  battery_group_->setStyleSheet("");
  battery_bar_->setEnabled(true);
  battery_bar_->setValue(percent);
  battery_bar_->setFormat(QString("%1%").arg(percent));

  QString chunk_color = "#2e7d32";
  QString status_text = "Estado: Normal";
  QString status_color = "#2e7d32";

  if (status == sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING) {
    status_text = "Estado: Cargando";
    status_color = "#1565c0";
  } else if (voltage < kBattCritVolt) {
    chunk_color = "#c62828";
    status_text = "¡BATERIA CRITICA!";
    status_color = "#c62828";
  } else if (voltage < kBattWarnVolt) {
    chunk_color = "#ef6c00";
    status_text = "Aviso: Bateria Baja";
    status_color = "#ef6c00";
  }

  battery_bar_->setStyleSheet(
    QString(
      "QProgressBar {"
      "  border: 1px solid #9e9e9e; border-radius: 4px; text-align: center;"
      "  background-color: #eeeeee; color: #111111; font-weight: bold;"
      "}"
      "QProgressBar::chunk { background-color: %1; border-radius: 3px; }")
      .arg(chunk_color));

  battery_voltage_label_->setText(QString("Voltaje: %1 V").arg(voltage, 0, 'f', 2));
  battery_voltage_label_->setStyleSheet("color: #111111; font-weight: bold; font-size: 11px;");

  battery_status_label_->setText(status_text);
  battery_status_label_->setStyleSheet(
    QString("color: %1; font-weight: bold; font-size: 11px;").arg(status_color));
}

void BatteryChassisWidget::applyRangeNoDataStyle()
{
  range_group_->setStyleSheet(
    "QGroupBox { color: #757575; border: 1px solid #bdbdbd; border-radius: 4px; margin-top: 6px; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }");

  RangeChannel empty;
  updateRangeCard(range_fl_label_, "FL (Del. Izq)", empty, false);
  updateRangeCard(range_fr_label_, "FR (Del. Der)", empty, false);
  updateRangeCard(range_rl_label_, "RL (Tras. Izq)", empty, false);
  updateRangeCard(range_rr_label_, "RR (Tras. Der)", empty, false);
}

void BatteryChassisWidget::applyImuNoDataStyle()
{
  imu_group_->setStyleSheet(
    "QGroupBox { color: #757575; border: 1px solid #bdbdbd; border-radius: 4px; margin-top: 6px; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 3px; }");
  imu_attitude_label_->setText("No Data (/imu)");
  imu_attitude_label_->setStyleSheet(
    "background-color: #e0e0e0; color: #616161; border: 1px solid #bdbdbd;"
    "border-radius: 4px; padding: 4px; font-weight: bold; font-size: 11px;");
  imu_gyro_label_->setText("Vel. Angular Z: No Data");
  imu_gyro_label_->setStyleSheet("color: #757575; font-size: 11px;");
}

}  // namespace rosbot_rviz_panel

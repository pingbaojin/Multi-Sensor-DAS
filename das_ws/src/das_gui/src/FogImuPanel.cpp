// Copyright (c) 2024 author:pbj
#include "das_gui/FogImuPanel.h"
#include "das_gui/RosManager.h"
#include "das_gui/ConfigManager.h"
#include <QGroupBox>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QDialog>
#include <QDebug>
#include <QStandardPaths>
#include <tf/tf.h>
#include <cmath>

namespace das_gui {

FogImuPanel::FogImuPanel(QWidget* parent)
  : SensorPanelWidget("FOG IMU (Fiber Optic Gyro)", parent)
  , fog_process_(new SensorProcessManager("FOG IMU", this))
{
  setupUi();

  connect(fog_process_, &SensorProcessManager::started,
          this, &FogImuPanel::onDriverStarted);
  connect(fog_process_, &SensorProcessManager::stopped,
          this, &FogImuPanel::onDriverStopped);
  connect(fog_process_, &SensorProcessManager::errorOccurred,
          this, &FogImuPanel::onDriverError);
}

void FogImuPanel::setupUi() {
  auto* layout = contentLayout();

  // --- Driver start/stop control ---
  auto* driver_ctrl = new QHBoxLayout();
  btn_start_stop_ = new QPushButton("Start FOG", this);
  btn_start_stop_->setCheckable(true);
  btn_start_stop_->setMinimumHeight(28);
  btn_start_stop_->setStyleSheet(
      "QPushButton { background-color: #444; font-weight: bold; } "
      "QPushButton:checked { background-color: #c0392b; color: white; }");
  btn_start_stop_->setToolTip("Start/Stop the FOG IMU driver node");
  connect(btn_start_stop_, &QPushButton::clicked,
          this, &FogImuPanel::onToggleDriver);
  driver_ctrl->addWidget(btn_start_stop_);
  driver_ctrl->addStretch();
  layout->addLayout(driver_ctrl);

  // --- Data labels grid ---
  auto* data_grid = new QGridLayout();
  int row = 0;

  // Gyroscope
  data_grid->addWidget(new QLabel("Gyro X:", this), row, 0);
  gyro_x_ = new QLabel("--", this);  gyro_x_->setStyleSheet("color: #e74c3c; font-weight: bold;");
  data_grid->addWidget(gyro_x_, row, 1);

  data_grid->addWidget(new QLabel("Gyro Y:", this), row, 2);
  gyro_y_ = new QLabel("--", this);  gyro_y_->setStyleSheet("color: #2ecc71; font-weight: bold;");
  data_grid->addWidget(gyro_y_, row, 3);
  ++row;

  data_grid->addWidget(new QLabel("Gyro Z:", this), row, 0);
  gyro_z_ = new QLabel("--", this);  gyro_z_->setStyleSheet("color: #3498db; font-weight: bold;");
  data_grid->addWidget(gyro_z_, row, 1);
  ++row;

  // Accelerometer
  data_grid->addWidget(new QLabel("Accel X:", this), row, 0);
  accel_x_ = new QLabel("--", this);  accel_x_->setStyleSheet("color: #e74c3c;");
  data_grid->addWidget(accel_x_, row, 1);

  data_grid->addWidget(new QLabel("Accel Y:", this), row, 2);
  accel_y_ = new QLabel("--", this);  accel_y_->setStyleSheet("color: #2ecc71;");
  data_grid->addWidget(accel_y_, row, 3);
  ++row;

  data_grid->addWidget(new QLabel("Accel Z:", this), row, 0);
  accel_z_ = new QLabel("--", this);  accel_z_->setStyleSheet("color: #3498db;");
  data_grid->addWidget(accel_z_, row, 1);
  ++row;

  // Orientation
  data_grid->addWidget(new QLabel("Roll:", this), row, 0);
  roll_ = new QLabel("--", this);
  data_grid->addWidget(roll_, row, 1);

  data_grid->addWidget(new QLabel("Pitch:", this), row, 2);
  pitch_ = new QLabel("--", this);
  data_grid->addWidget(pitch_, row, 3);
  ++row;

  data_grid->addWidget(new QLabel("Yaw:", this), row, 0);
  yaw_ = new QLabel("--", this);
  data_grid->addWidget(yaw_, row, 1);
  ++row;

  // FOG internal position
  data_grid->addWidget(new QLabel("FOG Lat:", this), row, 0);
  fog_lat_ = new QLabel("--", this);
  data_grid->addWidget(fog_lat_, row, 1);

  data_grid->addWidget(new QLabel("FOG Lon:", this), row, 2);
  fog_lon_ = new QLabel("--", this);
  data_grid->addWidget(fog_lon_, row, 3);
  ++row;

  data_grid->addWidget(new QLabel("FOG Alt:", this), row, 0);
  fog_alt_ = new QLabel("--", this);
  data_grid->addWidget(fog_alt_, row, 1);
  ++row;

  // GPS position
  data_grid->addWidget(new QLabel("GPS Lat:", this), row, 0);
  gps_lat_ = new QLabel("--", this);
  data_grid->addWidget(gps_lat_, row, 1);

  data_grid->addWidget(new QLabel("GPS Lon:", this), row, 2);
  gps_lon_ = new QLabel("--", this);
  data_grid->addWidget(gps_lon_, row, 3);
  ++row;

  data_grid->addWidget(new QLabel("GPS Alt:", this), row, 0);
  gps_alt_ = new QLabel("--", this);
  data_grid->addWidget(gps_alt_, row, 1);
  ++row;

  // GNSS status
  data_grid->addWidget(new QLabel("GNSS Status:", this), row, 0);
  gnss_status_ = new QLabel("No Fix", this);
  gnss_status_->setStyleSheet("font-weight: bold;");
  data_grid->addWidget(gnss_status_, row, 1);
  ++row;

  layout->addLayout(data_grid);

  // --- Mini plot ---
  mini_plot_ = new ImuPlotWidget("FOG Gyro (deg/s)", this);
  mini_plot_->configure(10.0, "deg/s", QColor(231, 76, 60),
                        QColor(46, 204, 113), QColor(52, 152, 219));
  layout->addWidget(mini_plot_);

  // --- Expand button ---
  auto* btn_layout = new QHBoxLayout();
  auto* btn_expand = new QPushButton("Plot >>", this);
  btn_expand->setMaximumWidth(80);
  connect(btn_expand, &QPushButton::clicked, this, &FogImuPanel::openExpandedPlot);
  btn_layout->addWidget(btn_expand);
  btn_layout->addStretch();
  layout->addLayout(btn_layout);
}

void FogImuPanel::onFogImu(const sensor_msgs::ImuConstPtr& msg) {
  notifyTopic("/FOGimu");
  updateImuLabels(msg);

  // Extract orientation
  double roll, pitch, yaw;
  tf::Quaternion q(
      msg->orientation.x, msg->orientation.y,
      msg->orientation.z, msg->orientation.w);
  tf::Matrix3x3(q).getRPY(roll, pitch, yaw);

  roll_->setText(QString::number(roll * 180.0 / M_PI, 'f', 2) + "°");
  pitch_->setText(QString::number(pitch * 180.0 / M_PI, 'f', 2) + "°");
  yaw_->setText(QString::number(yaw * 180.0 / M_PI, 'f', 2) + "°");

  // Push to mini plot (gyro data in deg/s)
  mini_plot_->pushData(
      msg->angular_velocity.x,
      msg->angular_velocity.y,
      msg->angular_velocity.z,
      msg->header.stamp.toSec());

  // Keep the expanded plots connected to the same live FOG stream.
  if (expanded_gyro_plot_) {
    expanded_gyro_plot_->pushData(
        msg->angular_velocity.x,
        msg->angular_velocity.y,
        msg->angular_velocity.z,
        msg->header.stamp.toSec());
  }
  if (expanded_accel_plot_) {
    expanded_accel_plot_->pushData(
        msg->linear_acceleration.x,
        msg->linear_acceleration.y,
        msg->linear_acceleration.z,
        msg->header.stamp.toSec());
  }

  fog_msg_count_++;
  setStatus(SensorStatus::OK);
  setStatusText(QString("Msg #%1").arg(fog_msg_count_));
}

void FogImuPanel::onFogImuRad(const sensor_msgs::ImuConstPtr& msg) {
  notifyTopic("/FOGimuRad");
  // Also push rad/s data for the expanded plot
  (void)msg;  // Use /FOGimu for plot; /FOGimuRad for alternate consumers
}

void FogImuPanel::onGnss(const sensor_msgs::NavSatFixConstPtr& msg) {
  notifyTopic("/gnss");
  switch (msg->status.status) {
    case sensor_msgs::NavSatStatus::STATUS_NO_FIX:
      gnss_status_->setText("No Fix");
      gnss_status_->setStyleSheet("color: red; font-weight: bold;");
      break;
    case sensor_msgs::NavSatStatus::STATUS_FIX:
      gnss_status_->setText("Fixed");
      gnss_status_->setStyleSheet("color: green; font-weight: bold;");
      break;
    case sensor_msgs::NavSatStatus::STATUS_SBAS_FIX:
      gnss_status_->setText("SBAS Fix");
      gnss_status_->setStyleSheet("color: green; font-weight: bold;");
      break;
    case sensor_msgs::NavSatStatus::STATUS_GBAS_FIX:
      gnss_status_->setText("GBAS Fix");
      gnss_status_->setStyleSheet("color: green; font-weight: bold;");
      break;
    default:
      gnss_status_->setText("Unknown");
      gnss_status_->setStyleSheet("color: orange; font-weight: bold;");
      break;
  }
}

void FogImuPanel::onFogPose(const geometry_msgs::PointConstPtr& msg) {
  notifyTopic("/FOGpose");
  fog_lat_->setText(QString::number(msg->x, 'f', 6) + "°");
  fog_lon_->setText(QString::number(msg->y, 'f', 6) + "°");
  fog_alt_->setText(QString::number(msg->z, 'f', 2) + "m");
}

void FogImuPanel::onGpsPose(const geometry_msgs::PointConstPtr& msg) {
  notifyTopic("/GPSpose");
  gps_lat_->setText(QString::number(msg->x, 'f', 6) + "°");
  gps_lon_->setText(QString::number(msg->y, 'f', 6) + "°");
  gps_alt_->setText(QString::number(msg->z, 'f', 2) + "m");
}

void FogImuPanel::updateImuLabels(const sensor_msgs::ImuConstPtr& msg) {
  gyro_x_->setText(QString::number(msg->angular_velocity.x, 'f', 4) + " deg/s");
  gyro_y_->setText(QString::number(msg->angular_velocity.y, 'f', 4) + " deg/s");
  gyro_z_->setText(QString::number(msg->angular_velocity.z, 'f', 4) + " deg/s");

  accel_x_->setText(QString::number(msg->linear_acceleration.x, 'f', 4));
  accel_y_->setText(QString::number(msg->linear_acceleration.y, 'f', 4));
  accel_z_->setText(QString::number(msg->linear_acceleration.z, 'f', 4));
}

void FogImuPanel::openExpandedPlot() {
  if (expanded_dialog_) {
    expanded_dialog_->show();
    expanded_dialog_->raise();
    return;
  }

  expanded_dialog_ = new QWidget(this, Qt::Window);
  expanded_dialog_->setWindowTitle("FOG IMU - Expanded Plot");
  expanded_dialog_->resize(800, 500);

  auto* layout = new QVBoxLayout(expanded_dialog_);

  expanded_gyro_plot_ = new ImuPlotWidget("FOG Gyro (deg/s)", expanded_dialog_);
  expanded_gyro_plot_->configure(30.0, "deg/s", QColor(231, 76, 60),
                                 QColor(46, 204, 113), QColor(52, 152, 219));
  layout->addWidget(expanded_gyro_plot_);

  expanded_accel_plot_ = new ImuPlotWidget("FOG Accel", expanded_dialog_);
  expanded_accel_plot_->configure(30.0, "accel",
                                  QColor(231, 76, 60), QColor(46, 204, 113),
                                  QColor(52, 152, 219));
  layout->addWidget(expanded_accel_plot_);

  expanded_dialog_->show();
}

// --- Driver management ---

void FogImuPanel::onToggleDriver() {
  if (fog_process_->isRunning()) {
    stopDriver();
  } else {
    startDriver();
  }
}

void FogImuPanel::startDriver() {
  auto& cfg = ConfigManager::instance();
  auto* sensor = cfg.sensorByName("fog_imu");

  QString port = sensor ? sensor->params.value("sensors.fog_imu.port", "/dev/ttyUSB0").toString()
                        : "/dev/ttyUSB0";
  int baud = sensor ? sensor->params.value("sensors.fog_imu.baud", 115200).toInt() : 115200;
  double lat0 = sensor ? sensor->params.value("sensors.fog_imu.lat0", 45.7278).toDouble() : 45.7278;
  double lon0 = sensor ? sensor->params.value("sensors.fog_imu.lon0", 126.6528).toDouble() : 126.6528;
  double alt0 = sensor ? sensor->params.value("sensors.fog_imu.alt0", 150.0).toDouble() : 150.0;

  // Resolve full path to rosrun for robustness
  QString rosrun = QStandardPaths::findExecutable("rosrun");
  if (rosrun.isEmpty()) {
    rosrun = "/opt/ros/noetic/bin/rosrun";
  }

  QStringList args;
  args << "imu_com" << "FOGimu_com"
       << QString("_port:=%1").arg(port)
       << QString("_baud:=%1").arg(baud)
       << QString("_lat0:=%1").arg(lat0)
       << QString("_lon0:=%1").arg(lon0)
       << QString("_alt0:=%1").arg(alt0);

  fog_process_->start(rosrun, args);
}

void FogImuPanel::stopDriver() {
  fog_process_->stop();
}

bool FogImuPanel::isDriverRunning() const {
  return fog_process_->isRunning();
}

void FogImuPanel::onDriverStarted() {
  btn_start_stop_->setText("Stop FOG");
  btn_start_stop_->setChecked(true);
  setStatusText("Driver running");
}

void FogImuPanel::onDriverStopped() {
  btn_start_stop_->setText("Start FOG");
  btn_start_stop_->setChecked(false);
  setStatusText("Driver stopped");
  setStatus(SensorStatus::IDLE);
}

void FogImuPanel::onDriverError(const QString& msg) {
  qWarning() << "FOG IMU driver error:" << msg;
  setStatusText("Error: " + msg);
  btn_start_stop_->setText("Start FOG");
  btn_start_stop_->setChecked(false);
  setStatus(SensorStatus::ERROR);
}

}  // namespace das_gui

// Copyright (c) 2024 author:pbj
#include "das_gui/MemsImuPanel.h"
#include "das_gui/RosManager.h"
#include "das_gui/ConfigManager.h"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QDialog>
#include <QDebug>
#include <QStandardPaths>

namespace das_gui {

MemsImuPanel::MemsImuPanel(QWidget* parent)
  : SensorPanelWidget("MEMS IMU (Honeywell)", parent)
  , mems_process_(new SensorProcessManager("MEMS IMU", this))
{
  setupUi();

  connect(mems_process_, &SensorProcessManager::started,
          this, &MemsImuPanel::onDriverStarted);
  connect(mems_process_, &SensorProcessManager::stopped,
          this, &MemsImuPanel::onDriverStopped);
  connect(mems_process_, &SensorProcessManager::errorOccurred,
          this, &MemsImuPanel::onDriverError);
}

void MemsImuPanel::setupUi() {
  auto* layout = contentLayout();

  // --- Driver start/stop control ---
  auto* driver_ctrl = new QHBoxLayout();
  btn_start_stop_ = new QPushButton("Start MEMS", this);
  btn_start_stop_->setCheckable(true);
  btn_start_stop_->setMinimumHeight(28);
  btn_start_stop_->setStyleSheet(
      "QPushButton { background-color: #444; font-weight: bold; } "
      "QPushButton:checked { background-color: #c0392b; color: white; }");
  btn_start_stop_->setToolTip("Start/Stop the MEMS IMU driver node");
  connect(btn_start_stop_, &QPushButton::clicked,
          this, &MemsImuPanel::onToggleDriver);
  driver_ctrl->addWidget(btn_start_stop_);
  driver_ctrl->addStretch();
  layout->addLayout(driver_ctrl);

  // --- Data labels grid ---
  auto* data_grid = new QGridLayout();
  int row = 0;

  // Gyroscope
  data_grid->addWidget(new QLabel("Gyro X:", this), row, 0);
  gyro_x_ = new QLabel("--", this);
  gyro_x_->setStyleSheet("color: #e74c3c; font-weight: bold;");
  data_grid->addWidget(gyro_x_, row, 1);

  data_grid->addWidget(new QLabel("Gyro Y:", this), row, 2);
  gyro_y_ = new QLabel("--", this);
  gyro_y_->setStyleSheet("color: #2ecc71; font-weight: bold;");
  data_grid->addWidget(gyro_y_, row, 3);
  ++row;

  data_grid->addWidget(new QLabel("Gyro Z:", this), row, 0);
  gyro_z_ = new QLabel("--", this);
  gyro_z_->setStyleSheet("color: #3498db; font-weight: bold;");
  data_grid->addWidget(gyro_z_, row, 1);
  ++row;

  // Accelerometer
  data_grid->addWidget(new QLabel("Accel X:", this), row, 0);
  accel_x_ = new QLabel("--", this);
  accel_x_->setStyleSheet("color: #e74c3c;");
  data_grid->addWidget(accel_x_, row, 1);

  data_grid->addWidget(new QLabel("Accel Y:", this), row, 2);
  accel_y_ = new QLabel("--", this);
  accel_y_->setStyleSheet("color: #2ecc71;");
  data_grid->addWidget(accel_y_, row, 3);
  ++row;

  data_grid->addWidget(new QLabel("Accel Z:", this), row, 0);
  accel_z_ = new QLabel("--", this);
  accel_z_->setStyleSheet("color: #3498db;");
  data_grid->addWidget(accel_z_, row, 1);
  ++row;

  layout->addLayout(data_grid);

  // --- Mini plot ---
  mini_plot_ = new ImuPlotWidget("MEMS Gyro (deg/s)", this);
  mini_plot_->configure(10.0, "deg/s", QColor(231, 76, 60),
                        QColor(46, 204, 113), QColor(52, 152, 219));
  layout->addWidget(mini_plot_);

  // --- Expand button ---
  auto* btn_layout = new QHBoxLayout();
  auto* btn_expand = new QPushButton("Plot >>", this);
  btn_expand->setMaximumWidth(80);
  connect(btn_expand, &QPushButton::clicked, this, &MemsImuPanel::openExpandedPlot);
  btn_layout->addWidget(btn_expand);
  btn_layout->addStretch();
  layout->addLayout(btn_layout);
}

void MemsImuPanel::onMemsImu(const sensor_msgs::ImuConstPtr& msg) {
  notifyTopic("/MEMSimu");
  updateImuLabels(msg);

  mini_plot_->pushData(
      msg->angular_velocity.x,
      msg->angular_velocity.y,
      msg->angular_velocity.z,
      msg->header.stamp.toSec());

  mems_msg_count_++;
  setStatus(SensorStatus::OK);
  setStatusText(QString("Msg #%1").arg(mems_msg_count_));
}

void MemsImuPanel::onMemsImuRad(const sensor_msgs::ImuConstPtr& msg) {
  notifyTopic("/MEMSimuRad");
  // The IMU driver applies axis remapping in the Rad variant.
  // We display the raw version; this callback is available for
  // alternate consumers that prefer the remapped axes.
  (void)msg;
}

void MemsImuPanel::updateImuLabels(const sensor_msgs::ImuConstPtr& msg,
                                    const QString& suffix) {
  (void)suffix;
  gyro_x_->setText(QString::number(msg->angular_velocity.x, 'f', 4) + " deg/s");
  gyro_y_->setText(QString::number(msg->angular_velocity.y, 'f', 4) + " deg/s");
  gyro_z_->setText(QString::number(msg->angular_velocity.z, 'f', 4) + " deg/s");

  accel_x_->setText(QString::number(msg->linear_acceleration.x, 'f', 4));
  accel_y_->setText(QString::number(msg->linear_acceleration.y, 'f', 4));
  accel_z_->setText(QString::number(msg->linear_acceleration.z, 'f', 4));
}

void MemsImuPanel::openExpandedPlot() {
  if (expanded_dialog_) {
    expanded_dialog_->show();
    expanded_dialog_->raise();
    return;
  }

  expanded_dialog_ = new QWidget(nullptr, Qt::Window);
  expanded_dialog_->setWindowTitle("MEMS IMU - Expanded Plot");
  expanded_dialog_->resize(800, 500);

  auto* layout = new QVBoxLayout(expanded_dialog_);

  auto* gyro_plot = new ImuPlotWidget("MEMS Gyro (deg/s)", expanded_dialog_);
  gyro_plot->configure(30.0, "deg/s", QColor(231, 76, 60),
                       QColor(46, 204, 113), QColor(52, 152, 219));
  layout->addWidget(gyro_plot);

  auto* accel_plot = new ImuPlotWidget("MEMS Accel", expanded_dialog_);
  accel_plot->configure(30.0, "accel",
                        QColor(231, 76, 60), QColor(46, 204, 113),
                        QColor(52, 152, 219));
  layout->addWidget(accel_plot);

  expanded_dialog_->show();
}

// --- Driver management ---

void MemsImuPanel::onToggleDriver() {
  if (mems_process_->isRunning()) {
    stopDriver();
  } else {
    startDriver();
  }
}

void MemsImuPanel::startDriver() {
  auto& cfg = ConfigManager::instance();
  auto* sensor = cfg.sensorByName("mems_imu");

  QString port = sensor ? sensor->params.value("sensors.mems_imu.port", "/dev/ttyUSB1").toString()
                        : "/dev/ttyUSB1";
  int baud = sensor ? sensor->params.value("sensors.mems_imu.baud", 115200).toInt() : 115200;

  // Resolve full path to rosrun for robustness
  QString rosrun = QStandardPaths::findExecutable("rosrun");
  if (rosrun.isEmpty()) {
    rosrun = "/opt/ros/noetic/bin/rosrun";
  }

  QStringList args;
  args << "imu_com" << "HoneyWellimu_com"
       << QString("_port:=%1").arg(port)
       << QString("_baud:=%1").arg(baud);

  mems_process_->start(rosrun, args);
}

void MemsImuPanel::stopDriver() {
  mems_process_->stop();
}

bool MemsImuPanel::isDriverRunning() const {
  return mems_process_->isRunning();
}

void MemsImuPanel::onDriverStarted() {
  btn_start_stop_->setText("Stop MEMS");
  btn_start_stop_->setChecked(true);
  setStatusText("Driver running");
}

void MemsImuPanel::onDriverStopped() {
  btn_start_stop_->setText("Start MEMS");
  btn_start_stop_->setChecked(false);
  setStatusText("Driver stopped");
  setStatus(SensorStatus::IDLE);
}

void MemsImuPanel::onDriverError(const QString& msg) {
  qWarning() << "MEMS IMU driver error:" << msg;
  setStatusText("Error: " + msg);
  btn_start_stop_->setText("Start MEMS");
  btn_start_stop_->setChecked(false);
  setStatus(SensorStatus::ERROR);
}

}  // namespace das_gui

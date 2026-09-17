// Copyright (c) 2024 author:pbj
#include "das_gui/LiDARPanel.h"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QStandardPaths>
#include <QDebug>

namespace das_gui {

LiDARPanel::LiDARPanel(QWidget* parent)
  : SensorPanelWidget("LiDAR (LeiShen CX)", parent)
  , lidar_process_(new SensorProcessManager("LiDAR", this))
{
  setupUi();

  connect(lidar_process_, &SensorProcessManager::started,
          this, &LiDARPanel::onDriverStarted);
  connect(lidar_process_, &SensorProcessManager::stopped,
          this, &LiDARPanel::onDriverStopped);
  connect(lidar_process_, &SensorProcessManager::errorOccurred,
          this, &LiDARPanel::onDriverError);
}

void LiDARPanel::setupUi() {
  auto* layout = contentLayout();

  // --- Driver start/stop control ---
  auto* driver_ctrl = new QHBoxLayout();
  btn_start_stop_ = new QPushButton("Start LiDAR", this);
  btn_start_stop_->setCheckable(true);
  btn_start_stop_->setMinimumHeight(28);
  btn_start_stop_->setStyleSheet(
      "QPushButton { background-color: #444; font-weight: bold; } "
      "QPushButton:checked { background-color: #c0392b; color: white; }");
  btn_start_stop_->setToolTip("Start/Stop the LiDAR driver (roslaunch)");
  connect(btn_start_stop_, &QPushButton::clicked,
          this, &LiDARPanel::onToggleDriver);
  driver_ctrl->addWidget(btn_start_stop_);
  driver_ctrl->addStretch();
  layout->addLayout(driver_ctrl);

  // --- Point Cloud 2D Preview ---
  pointcloud_widget_ = new PointCloudWidget(this);
  pointcloud_widget_->setMinimumHeight(200);
  layout->addWidget(pointcloud_widget_, 1);

  // --- Stats bar ---
  auto* stats_layout = new QHBoxLayout();
  point_count_ = new QLabel("Points: 0", this);
  frame_rate_ = new QLabel("Rate: 0 Hz", this);

  stats_layout->addWidget(point_count_);
  stats_layout->addWidget(frame_rate_);
  stats_layout->addStretch();
  layout->addLayout(stats_layout);
}

void LiDARPanel::onPointCloud(const sensor_msgs::PointCloud2ConstPtr& msg) {
  notifyTopic("/lslidar_point_cloud");
  pointcloud_widget_->setPointCloud(msg);

  point_count_val_ = msg->height * msg->width;
  point_count_->setText(QString("Points: %1").arg(point_count_val_));

  // Frame rate tracking
  if (!last_msg_time_.isZero()) {
    double dt = (msg->header.stamp - last_msg_time_).toSec();
    if (dt > 0.001) {
      frame_rate_val_ = 1.0 / dt;
      frame_rate_->setText(QString("Rate: %1 Hz").arg(frame_rate_val_, 0, 'f', 1));
    }
  }
  last_msg_time_ = msg->header.stamp;

  setStatus(SensorStatus::OK);
}

// --- Driver management ---

void LiDARPanel::onToggleDriver() {
  if (lidar_process_->isRunning()) {
    stopDriver();
  } else {
    startDriver();
  }
}

void LiDARPanel::startDriver() {
  QString bash = QStandardPaths::findExecutable("bash");
  if (bash.isEmpty()) {
    bash = "/bin/bash";
  }

  // Resolve full path to roslaunch
  QString roslaunch = QStandardPaths::findExecutable("roslaunch");
  if (roslaunch.isEmpty()) {
    roslaunch = "/opt/ros/noetic/bin/roslaunch";
  }

  const QString command =
      "ip route del 192.168.1.0/24 dev enp4s0 2>/dev/null "
      "|| sudo -n ip route del 192.168.1.0/24 dev enp4s0 2>/dev/null "
      "|| true\n"
      "exec \"" + roslaunch + "\" lslidar_cx_driver lslidar_cx.launch";

  lidar_process_->start(bash, QStringList() << "-lc" << command);
}

void LiDARPanel::stopDriver() {
  lidar_process_->stop();
}

bool LiDARPanel::isDriverRunning() const {
  return lidar_process_->isRunning();
}

void LiDARPanel::onDriverStarted() {
  btn_start_stop_->setText("Stop LiDAR");
  btn_start_stop_->setChecked(true);
  setStatusText("Driver running");
}

void LiDARPanel::onDriverStopped() {
  btn_start_stop_->setText("Start LiDAR");
  btn_start_stop_->setChecked(false);
  setStatusText("Driver stopped");
  setStatus(SensorStatus::IDLE);
}

void LiDARPanel::onDriverError(const QString& msg) {
  qWarning() << "LiDAR driver error:" << msg;
  setStatusText("Error: " + msg);
  btn_start_stop_->setText("Start LiDAR");
  btn_start_stop_->setChecked(false);
  btn_start_stop_->setToolTip("Last error: " + msg);
  setStatus(SensorStatus::ERROR);
}

}  // namespace das_gui

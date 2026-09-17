// Copyright (c) 2024 author:pbj
#include "das_gui/CameraPanel.h"
#include "das_gui/RosManager.h"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QDebug>
#include <QStandardPaths>
#include <opencv2/imgproc/imgproc.hpp>

namespace das_gui {

CameraPanel::CameraPanel(QWidget* parent)
  : SensorPanelWidget("Camera (Gemini 335L)", parent)
  , it_(nullptr)
  , camera_process_(new SensorProcessManager("Camera", this))
{
  setupUi();

  connect(camera_process_, &SensorProcessManager::started,
          this, &CameraPanel::onDriverStarted);
  connect(camera_process_, &SensorProcessManager::stopped,
          this, &CameraPanel::onDriverStopped);
  connect(camera_process_, &SensorProcessManager::errorOccurred,
          this, &CameraPanel::onDriverError);
}

CameraPanel::~CameraPanel() {
  sub_rgb_.shutdown();
  sub_depth_.shutdown();
  delete it_;
}

void CameraPanel::initSubscribers() {
  auto& ros_mgr = RosManager::instance();

  it_ = new image_transport::ImageTransport(ros_mgr.nh());

  // Subscribe to compressed or raw image topics
  // image_transport figures out the transport automatically
  sub_rgb_ = it_->subscribe("/camera/color/image_raw", 1,
      boost::bind(&CameraPanel::onRgbImage, this, _1));
  sub_depth_ = it_->subscribe("/camera/depth/image_raw", 1,
      boost::bind(&CameraPanel::onDepthImage, this, _1));

  qDebug() << "CameraPanel: subscribed to /camera/color/image_raw and /camera/depth/image_raw";
}

void CameraPanel::setupUi() {
  auto* layout = contentLayout();

  // --- Driver start/stop control ---
  auto* driver_ctrl = new QHBoxLayout();
  btn_start_stop_ = new QPushButton("Start Camera", this);
  btn_start_stop_->setCheckable(true);
  btn_start_stop_->setMinimumHeight(28);
  btn_start_stop_->setStyleSheet(
      "QPushButton { background-color: #444; font-weight: bold; } "
      "QPushButton:checked { background-color: #c0392b; color: white; }");
  btn_start_stop_->setToolTip("Start/Stop the Orbbec Camera driver (roslaunch)");
  connect(btn_start_stop_, &QPushButton::clicked,
          this, &CameraPanel::onToggleDriver);
  driver_ctrl->addWidget(btn_start_stop_);
  driver_ctrl->addStretch();
  layout->addLayout(driver_ctrl);

  // --- Side-by-side image views ---
  auto* img_layout = new QHBoxLayout();

  rgb_view_ = new ImageViewWidget("RGB", this);
  rgb_view_->setMinimumSize(280, 210);
  img_layout->addWidget(rgb_view_);

  depth_view_ = new ImageViewWidget("Depth", this);
  depth_view_->setMinimumSize(280, 210);
  depth_view_->setApplyColormap(true);  // Apply JET colormap to depth
  img_layout->addWidget(depth_view_);

  layout->addLayout(img_layout, 1);

  // --- Stats bar ---
  auto* stats_layout = new QHBoxLayout();

  fps_rgb_ = new QLabel("RGB: 0 FPS", this);
  fps_depth_ = new QLabel("Depth: 0 FPS", this);
  pc_count_ = new QLabel("PC: 0 pts", this);

  stats_layout->addWidget(fps_rgb_);
  stats_layout->addWidget(fps_depth_);
  stats_layout->addWidget(pc_count_);
  stats_layout->addStretch();

  layout->addLayout(stats_layout);
}

void CameraPanel::onRgbImage(const sensor_msgs::ImageConstPtr& msg) {
  try {
    notifyTopic("/camera/color/image_raw");
    cv::Mat frame = cv_bridge::toCvCopy(msg, msg->encoding)->image;

    // Throttle: skip frame if we're falling behind
    rgb_frame_count_++;
    if (rgb_frame_count_ % 2 == 0) {  // Show every other frame (~15fps from 30fps)
      rgb_view_->setImage(frame);
    }

    // Update FPS
    if (!last_rgb_time_.isZero()) {
      double dt = (msg->header.stamp - last_rgb_time_).toSec();
      if (dt > 0.5) {  // Update FPS display every 0.5s
        double fps = 1.0 / dt;
        fps_rgb_->setText(QString("RGB: %1 FPS").arg(fps, 0, 'f', 1));
        rgb_view_->setFps(fps);
      }
    }
    last_rgb_time_ = msg->header.stamp;

    setStatus(SensorStatus::OK);
  } catch (const cv_bridge::Exception& e) {
    qWarning() << "CameraPanel: cv_bridge error on RGB:" << e.what();
  }
}

void CameraPanel::onDepthImage(const sensor_msgs::ImageConstPtr& msg) {
  try {
    notifyTopic("/camera/depth/image_raw");
    cv::Mat frame = cv_bridge::toCvCopy(msg, msg->encoding)->image;

    // For 16-bit depth, normalize to 8-bit for colormap
    depth_frame_count_++;
    if (depth_frame_count_ % 2 == 0) {
      depth_view_->setImage(frame);
    }

    // Update FPS
    if (!last_depth_time_.isZero()) {
      double dt = (msg->header.stamp - last_depth_time_).toSec();
      if (dt > 0.5) {
        double fps = 1.0 / dt;
        fps_depth_->setText(QString("Depth: %1 FPS").arg(fps, 0, 'f', 1));
        depth_view_->setFps(fps);
      }
    }
    last_depth_time_ = msg->header.stamp;
  } catch (const cv_bridge::Exception& e) {
    qWarning() << "CameraPanel: cv_bridge error on Depth:" << e.what();
  }
}

void CameraPanel::onDepthPoints(const sensor_msgs::PointCloud2ConstPtr& msg) {
  int count = msg->height * msg->width;
  pc_count_->setText(QString("PC: %1 pts").arg(count));
}

// --- Driver management ---

void CameraPanel::onToggleDriver() {
  if (camera_process_->isRunning()) {
    stopDriver();
  } else {
    startDriver();
  }
}

void CameraPanel::startDriver() {
  // Resolve full path to roslaunch
  QString roslaunch = QStandardPaths::findExecutable("roslaunch");
  if (roslaunch.isEmpty()) {
    roslaunch = "/opt/ros/noetic/bin/roslaunch";
  }

  QStringList args;
  args << "orbbec_camera" << "gemini_330_series.launch";

  camera_process_->start(roslaunch, args);
}

void CameraPanel::stopDriver() {
  camera_process_->stop();
}

bool CameraPanel::isDriverRunning() const {
  return camera_process_->isRunning();
}

void CameraPanel::onDriverStarted() {
  btn_start_stop_->setText("Stop Camera");
  btn_start_stop_->setChecked(true);
  setStatusText("Driver running");
}

void CameraPanel::onDriverStopped() {
  btn_start_stop_->setText("Start Camera");
  btn_start_stop_->setChecked(false);
  setStatusText("Driver stopped");
  setStatus(SensorStatus::IDLE);
}

void CameraPanel::onDriverError(const QString& msg) {
  qWarning() << "Camera driver error:" << msg;
  setStatusText("Error: " + msg);
  btn_start_stop_->setText("Start Camera");
  btn_start_stop_->setChecked(false);
  setStatus(SensorStatus::ERROR);
}

}  // namespace das_gui

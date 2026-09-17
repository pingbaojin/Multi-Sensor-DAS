// Copyright (c) 2024 author:pbj
#include "das_gui/MainWindow.h"
#include "das_gui/RosManager.h"
#include "das_gui/ConfigManager.h"
#include "das_gui/SensorProcessManager.h"
#include "das_gui/RecordDialog.h"
#include <QApplication>
#include <QMenuBar>
#include <QMenu>
#include <QAction>
#include <QMessageBox>
#include <QFileDialog>
#include <QDialog>
#include <QFormLayout>
#include <QDialogButtonBox>
#include <QLineEdit>
#include <QSpinBox>
#include <QComboBox>
#include <QScrollArea>
#include <QDebug>
#include <QFile>
#include <QDir>
#include <QStyle>
#include <QDesktopServices>
#include <QUrl>
#include <QStandardPaths>
#include <QDir>
#include <QFile>
#include <ros/package.h>

namespace das_gui {

MainWindow::MainWindow(QWidget* parent)
  : QMainWindow(parent)
{
  setupUi();
}

MainWindow::~MainWindow() {
  if (bag_controller_ && bag_controller_->isRecording()) {
    bag_controller_->stopRecording();
  }
  if (monitor_process_ && monitor_process_->isRunning()) {
    monitor_process_->stop();
  }
}

void MainWindow::setupUi() {
  // Window properties
  auto& cfg = ConfigManager::instance();
  setWindowTitle("Multi-Sensor Data Acquisition Software@pbj");
  resize(1980, 1080);
  setMinimumSize(1366, 768);

  // Create TF transform manager
  tf_process_ = new SensorProcessManager("TF Transforms", this);
  monitor_process_ = new SensorProcessManager("Multi Robot Monitor", this);

  setupToolBar();
  setupStatusBar();
  setupCentralWidget();
  // Create recording controller BEFORE connectSignals
  bag_controller_ = new RosBagController(this);

  connectSignals();
}

void MainWindow::setupToolBar() {
  auto* toolbar = addToolBar("Main Toolbar");
  toolbar->setMovable(false);
  toolbar->setIconSize(QSize(24, 24));

  // Record toggle
  act_record_ = toolbar->addAction("⏺ Record");
  act_record_->setCheckable(true);
  act_record_->setToolTip("Start/Stop rosbag recording");
  act_record_->setIcon(QApplication::style()->standardIcon(QStyle::SP_MediaPlay));
  connect(act_record_, &QAction::triggered, this, &MainWindow::toggleRecording);

  // Remote monitor toggle
  act_monitor_ = toolbar->addAction("Monitor");
  act_monitor_->setCheckable(true);
  act_monitor_->setToolTip("Start/Stop multi-robot remote monitor");
  act_monitor_->setIcon(QApplication::style()->standardIcon(QStyle::SP_ComputerIcon));
  connect(act_monitor_, &QAction::triggered, this, &MainWindow::toggleMonitor);

  toolbar->addSeparator();

  // Config
  act_config_ = toolbar->addAction("⚙ Config");
  act_config_->setToolTip("Configure sensor and recording settings");
  connect(act_config_, &QAction::triggered, this, &MainWindow::showConfigDialog);

  toolbar->addSeparator();

  // Help
  auto* act_about = toolbar->addAction("? About");
  connect(act_about, &QAction::triggered, this, &MainWindow::showAboutDialog);
}

void MainWindow::setupStatusBar() {
  // System status indicator
  status_led_ = new QLabel(this);
  status_led_->setFixedSize(12, 12);
  status_led_->setStyleSheet(
      "background-color: #9E9E9E; border-radius: 6px;");
  statusBar()->addWidget(status_led_);

  status_text_ = new QLabel("Initializing...", this);
  statusBar()->addWidget(status_text_, 1);

  // Recording status
  rec_status_ = new QLabel("⏺ OFF", this);
  rec_status_->setStyleSheet("color: gray; font-weight: bold; padding: 0 8px;");
  statusBar()->addWidget(rec_status_);

  rec_details_ = new QLabel("", this);
  statusBar()->addWidget(rec_details_);

  // Author credit (permanent, right-aligned)
  auto* author_label = new QLabel("author:pbj", this);
  author_label->setStyleSheet("color: #888; padding: 0 8px; font-size: 11px;");
  statusBar()->addPermanentWidget(author_label);

  // Status update timer
  status_timer_ = new QTimer(this);
  connect(status_timer_, &QTimer::timeout, this, &MainWindow::updateStatusBar);
  status_timer_->start(1000);  // Every 1 second
}

void MainWindow::setupCentralWidget() {
  auto* central = new QWidget(this);
  auto* outer_layout = new QVBoxLayout(central);
  outer_layout->setContentsMargins(8, 8, 8, 8);
  outer_layout->setSpacing(8);

  // Scroll area containing sensor panels
  auto* scroll = new QScrollArea(central);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

  auto* scroll_content = new QWidget(scroll);
  auto* grid = new QGridLayout(scroll_content);
  grid->setContentsMargins(0, 0, 0, 0);
  grid->setSpacing(6);
  grid->setColumnStretch(0, 1);
  grid->setColumnStretch(1, 1);
  grid->setColumnStretch(2, 1);
  grid->setRowStretch(0, 1);
  grid->setRowStretch(1, 1);

  // Create sensor panels
  fog_panel_ = new FogImuPanel(scroll_content);
  mems_panel_ = new MemsImuPanel(scroll_content);
  gnss_panel_ = new GnssPanel(scroll_content);
  lidar_panel_ = new LiDARPanel(scroll_content);
  camera_panel_ = new CameraPanel(scroll_content);
  uwb_panel_ = new UwbPanel(scroll_content);

  // Auto-start TF transforms when any sensor driver starts
  connect(fog_panel_->processManager(), &SensorProcessManager::started,
          this, &MainWindow::startTfTransforms);
  connect(mems_panel_->processManager(), &SensorProcessManager::started,
          this, &MainWindow::startTfTransforms);
  connect(lidar_panel_->processManager(), &SensorProcessManager::started,
          this, &MainWindow::startTfTransforms);
  connect(camera_panel_->processManager(), &SensorProcessManager::started,
          this, &MainWindow::startTfTransforms);

  // Arrange in grid: 3 columns, 2 rows
  // Row 0: FOG | MEMS | LiDAR
  // Row 1: GNSS | UWB | Camera
  grid->addWidget(fog_panel_, 0, 0);
  grid->addWidget(mems_panel_, 0, 1);
  grid->addWidget(lidar_panel_, 0, 2);
  grid->addWidget(gnss_panel_, 1, 0);
  grid->addWidget(uwb_panel_, 1, 1);
  grid->addWidget(camera_panel_, 1, 2);

  scroll->setWidget(scroll_content);
  outer_layout->addWidget(scroll, 1);

  setCentralWidget(central);
}

void MainWindow::connectSignals() {
  // Recording controller signals — use direct slot connections
  connect(bag_controller_, &RosBagController::recordingStarted,
          this, &MainWindow::onRecordingStarted);
  connect(bag_controller_, &RosBagController::recordingStopped,
          this, &MainWindow::onRecordingStopped);
  connect(bag_controller_, &RosBagController::recordingError,
          this, &MainWindow::onRecordingError);
  connect(bag_controller_, &RosBagController::statsUpdated,
          this, &MainWindow::updateRecordingStats);

  connect(monitor_process_, &SensorProcessManager::started,
          this, &MainWindow::onMonitorStarted);
  connect(monitor_process_, &SensorProcessManager::stopped,
          this, &MainWindow::onMonitorStopped);
  connect(monitor_process_, &SensorProcessManager::errorOccurred,
          this, &MainWindow::onMonitorError);
}

// --- Recording signal slot implementations ---
void MainWindow::onRecordingStarted(const QString& path) {
  statusBar()->showMessage("Recording started: " + path, 5000);
  rec_status_->setText("⏺ REC");
  rec_status_->setStyleSheet("color: red; font-weight: bold; padding: 0 8px;");
  // Toggle toolbar button to "Stop" state
  act_record_->setText("⏹ Stop");
  act_record_->setToolTip("Stop rosbag recording");
  act_record_->setIcon(QApplication::style()->standardIcon(QStyle::SP_MediaStop));
  act_record_->setChecked(true);
}

void MainWindow::onRecordingStopped() {
  statusBar()->showMessage("Recording stopped", 3000);
  rec_status_->setText("⏺ OFF");
  rec_status_->setStyleSheet("color: gray; font-weight: bold; padding: 0 8px;");
  rec_details_->setText("");
  // Toggle toolbar button back to "Record" state
  act_record_->setText("⏺ Record");
  act_record_->setToolTip("Start/Stop rosbag recording");
  act_record_->setIcon(QApplication::style()->standardIcon(QStyle::SP_MediaPlay));
  act_record_->setChecked(false);
}

void MainWindow::onRecordingError(const QString& msg) {
  QMessageBox::warning(this, "Recording Error", msg);
  // Reset button to "Record" state on error
  act_record_->setText("⏺ Record");
  act_record_->setToolTip("Start/Stop rosbag recording");
  act_record_->setIcon(QApplication::style()->standardIcon(QStyle::SP_MediaPlay));
  act_record_->setChecked(false);
}

void MainWindow::onMonitorStarted() {
  statusBar()->showMessage("Monitor started", 5000);
  act_monitor_->setText("Stop Monitor");
  act_monitor_->setToolTip("Stop multi-robot remote monitor");
  act_monitor_->setIcon(QApplication::style()->standardIcon(QStyle::SP_MediaStop));
  act_monitor_->setChecked(true);
}

void MainWindow::onMonitorStopped() {
  statusBar()->showMessage("Monitor stopped", 3000);
  act_monitor_->setText("Monitor");
  act_monitor_->setToolTip("Start/Stop multi-robot remote monitor");
  act_monitor_->setIcon(QApplication::style()->standardIcon(QStyle::SP_ComputerIcon));
  act_monitor_->setChecked(false);
}

void MainWindow::onMonitorError(const QString& msg) {
  QMessageBox::warning(this, "Monitor Error", msg);
  act_monitor_->setText("Monitor");
  act_monitor_->setToolTip("Start/Stop multi-robot remote monitor");
  act_monitor_->setIcon(QApplication::style()->standardIcon(QStyle::SP_ComputerIcon));
  act_monitor_->setChecked(false);
}

void MainWindow::initRos() {
  auto& ros_mgr = RosManager::instance();

  // The monitor must receive heartbeats from actual message callbacks.
  topic_monitor_ = new TopicMonitor(this);

  // Register topics with expected rates and timeouts
  topic_monitor_->registerTopic("/FOGimu", 100.0, 2.0);
  topic_monitor_->registerTopic("/FOGimuRad", 100.0, 2.0);
  topic_monitor_->registerTopic("/MEMSimu", 100.0, 2.0);
  topic_monitor_->registerTopic("/MEMSimuRad", 100.0, 2.0);
  topic_monitor_->registerTopic("/gnss", 1.0, 5.0);
  topic_monitor_->registerTopic("/FOGpose", 1.0, 5.0);
  topic_monitor_->registerTopic("/GPSpose", 1.0, 5.0);
  topic_monitor_->registerTopic("/lslidar_point_cloud", 10.0, 3.0);
  topic_monitor_->registerTopic("/camera/color/image_raw", 30.0, 3.0);
  topic_monitor_->registerTopic("/camera/depth/image_raw", 30.0, 3.0);
  for (const QString& topic : UwbPanel::monitoredTopics()) {
    topic_monitor_->registerTopic(topic.toStdString(), 10.0, 5.0);
  }

  connect(topic_monitor_, &TopicMonitor::statusChanged,
          this, &MainWindow::onTopicStatusChanged);

  // Camera callbacks come directly from image_transport's ROS thread, so
  // queue every heartbeat into the monitor's Qt thread.
  auto connectHeartbeat = [this](SensorPanelWidget* panel) {
    connect(panel, &SensorPanelWidget::topicMessageReceived,
            topic_monitor_, [this](const QString& topic) {
              enableSensorGroupForTopic(topic);
              topic_monitor_->heartbeat(topic.toStdString());
            }, Qt::QueuedConnection);
  };
  connectHeartbeat(fog_panel_);
  connectHeartbeat(mems_panel_);
  connectHeartbeat(lidar_panel_);
  connectHeartbeat(camera_panel_);
  connectHeartbeat(uwb_panel_);

  auto connectDriverMonitoring = [this](SensorProcessManager* process,
                                        const QString& sensor) {
    connect(process, &SensorProcessManager::started, this,
            [this, sensor]() { setSensorMonitoringEnabled(sensor, true); });
    connect(process, &SensorProcessManager::stopped, this,
            [this, sensor]() { setSensorMonitoringEnabled(sensor, false); });
  };
  connectDriverMonitoring(fog_panel_->processManager(), "fog");
  connectDriverMonitoring(mems_panel_->processManager(), "mems");
  connectDriverMonitoring(lidar_panel_->processManager(), "lidar");
  connectDriverMonitoring(camera_panel_->processManager(), "camera");
  connectDriverMonitoring(uwb_panel_->processManager(), "uwb");

  // === FOG IMU topics ===
  ros_mgr.subscribe<sensor_msgs::Imu>(
      "/FOGimu", 100,
      &FogImuPanel::onFogImu, fog_panel_);

  ros_mgr.subscribe<sensor_msgs::Imu>(
      "/FOGimuRad", 100,
      &FogImuPanel::onFogImuRad, fog_panel_);

  ros_mgr.subscribe<sensor_msgs::NavSatFix>(
      "/gnss", 50,
      &FogImuPanel::onGnss, fog_panel_);

  ros_mgr.subscribe<geometry_msgs::Point>(
      "/FOGpose", 50,
      &FogImuPanel::onFogPose, fog_panel_);

  ros_mgr.subscribe<geometry_msgs::Point>(
      "/GPSpose", 50,
      &FogImuPanel::onGpsPose, fog_panel_);

  // === MEMS IMU topics ===
  ros_mgr.subscribe<sensor_msgs::Imu>(
      "/MEMSimu", 100,
      &MemsImuPanel::onMemsImu, mems_panel_);

  ros_mgr.subscribe<sensor_msgs::Imu>(
      "/MEMSimuRad", 100,
      &MemsImuPanel::onMemsImuRad, mems_panel_);

  // === GNSS topics (also routed to GnssPanel) ===
  ros_mgr.subscribe<sensor_msgs::NavSatFix>(
      "/gnss", 50,
      &GnssPanel::onGnss, gnss_panel_);

  ros_mgr.subscribe<geometry_msgs::Point>(
      "/FOGpose", 50,
      &GnssPanel::onFogPose, gnss_panel_);

  ros_mgr.subscribe<geometry_msgs::Point>(
      "/GPSpose", 50,
      &GnssPanel::onGpsPose, gnss_panel_);

  // === LiDAR topics ===
  ros_mgr.subscribe<sensor_msgs::PointCloud2>(
      "/lslidar_point_cloud", 10,
      &LiDARPanel::onPointCloud, lidar_panel_);

  // === Camera (image_transport subscribers initialized in CameraPanel) ===
  camera_panel_->initSubscribers();

  // === UWB LinkTrack topics ===
  ros_mgr.subscribe<nlink_parser::LinktrackTagframe0>(
      "/nlink_linktrack_tagframe0", 100,
      &UwbPanel::onTagFrame0, uwb_panel_);
  ros_mgr.subscribe<nlink_parser::LinktrackNodeframe1>(
      "/nlink_linktrack_nodeframe1", 100,
      &UwbPanel::onNodeFrame1, uwb_panel_);
  ros_mgr.subscribe<nlink_parser::LinktrackNodeframe2>(
      "/nlink_linktrack_nodeframe2", 100,
      &UwbPanel::onNodeFrame2, uwb_panel_);
  ros_mgr.subscribe<nlink_parser::LinktrackNodeframe3>(
      "/nlink_linktrack_nodeframe3", 100,
      &UwbPanel::onNodeFrame3, uwb_panel_);
  ros_mgr.subscribe<nlink_parser::LinktrackNodeframe4>(
      "/nlink_linktrack_nodeframe4", 100,
      &UwbPanel::onNodeFrame4, uwb_panel_);
  ros_mgr.subscribe<nlink_parser::LinktrackNodeframe5>(
      "/nlink_linktrack_nodeframe5", 100,
      &UwbPanel::onNodeFrame5, uwb_panel_);
  ros_mgr.subscribe<nlink_parser::LinktrackAnchorframe0>(
      "/nlink_linktrack_anchorframe0", 100,
      &UwbPanel::onAnchorFrame0, uwb_panel_);
  uwb_panel_->initSubscribers(ros_mgr.nh());

  topic_monitor_->start(1000);

  status_text_->setText("ROS connected — waiting for sensor data...");
  status_led_->setStyleSheet(
      "background-color: #FFC107; border-radius: 6px;");  // Yellow = waiting
}

void MainWindow::loadConfig() {
  auto& cfg = ConfigManager::instance();

  // Try to load from default locations
  bool loaded = false;

  // 1. Try ROS param "config_file"
  ros::NodeHandle nh("~");
  std::string config_path;
  if (nh.getParam("config_file", config_path)) {
    loaded = cfg.loadFromFile(config_path);
  }

  // 2. Try default package path
  if (!loaded) {
    try {
      std::string pkg_path = ros::package::getPath("das_gui");
      loaded = cfg.loadFromFile(pkg_path + "/config/das_gui_config.yaml");
    } catch (...) {
      qDebug() << "MainWindow: cannot find das_gui package, using defaults";
    }
  }

  if (loaded) {
    setWindowTitle("Multi-Sensor Data Acquisition Software@pbj");
    statusBar()->showMessage("Configuration loaded", 3000);
  } else {
    setWindowTitle("Multi-Sensor Data Acquisition Software@pbj");
    statusBar()->showMessage("Using default configuration", 3000);
  }
}

// --- TF transform management ---

void MainWindow::startTfTransforms() {
  if (tf_process_->isRunning()) return;

  // Build absolute path to static_transforms.launch (belt-and-suspenders
  // together with SensorProcessManager's ROS_PACKAGE_PATH enrichment).
  QString launch_file;
  try {
    std::string das_pkg = ros::package::getPath("das_gui");
    launch_file = QString::fromStdString(das_pkg) + "/launch/static_transforms.launch";
  } catch (const ros::Exception& e) {
    qWarning() << "MainWindow: cannot resolve das_gui path:" << e.what();
  }

  if (launch_file.isEmpty() || !QFile::exists(launch_file)) {
    qWarning() << "MainWindow: static_transforms.launch not found at" << launch_file;
    return;
  }

  // Resolve full path to roslaunch for robustness
  QString roslaunch = QStandardPaths::findExecutable("roslaunch");
  if (roslaunch.isEmpty()) {
    roslaunch = "/opt/ros/noetic/bin/roslaunch";
  }

  QStringList args;
  args << launch_file;
  tf_process_->start(roslaunch, args);
}

void MainWindow::stopTfTransforms() {
  tf_process_->stop();
}

void MainWindow::toggleRecording() {
  if (bag_controller_->isRecording()) {
    bag_controller_->stopRecording();
  } else {
    RecordDialog dlg(this);

    // Pre-populate output directory from config
    auto& cfg = ConfigManager::instance();
    const auto& rec_cfg = cfg.recordingConfig();
    dlg.setOutputDirectory(
        QString::fromStdString(rec_cfg.default_directory));
    dlg.setCompression(QString::fromStdString(rec_cfg.compression));
    dlg.setMaxFileSizeMB(rec_cfg.max_file_size_mb);
    dlg.setMaxDurationMin(rec_cfg.max_duration_min);

    if (dlg.exec() != QDialog::Accepted) {
      act_record_->setChecked(false);
      return;
    }

    // Build full bag path
    QString bag_path = dlg.outputDirectory() + "/" + dlg.bagFilename();

    // Start recording with user-selected options
    if (!bag_controller_->startRecording(
            bag_path.toStdString(),
            dlg.selectedTopics(),
            dlg.compression(),
            dlg.maxFileSizeMB(),
            dlg.maxDurationMin())) {
      QMessageBox::warning(this, "Recording Error",
                           "Failed to start recording. Check console output.");
      act_record_->setChecked(false);
    }
  }
}

void MainWindow::toggleMonitor() {
  if (monitor_process_->isRunning()) {
    monitor_process_->stop();
    return;
  }

  QString bash = QStandardPaths::findExecutable("bash");
  if (bash.isEmpty()) {
    bash = "/bin/bash";
  }

  const QString command =
      "trap 'kill ${monitor_pid:-} ${broker_pid:-} 2>/dev/null; wait 2>/dev/null' EXIT TERM INT\n"
      "mosquitto -c /tmp/mosquitto_lan.conf -v &\n"
      "broker_pid=$!\n"
      "ip route del 192.168.1.0/24 dev enp4s0 2>/dev/null "
      "|| sudo -n ip route del 192.168.1.0/24 dev enp4s0 2>/dev/null "
      "|| true\n"
      "roslaunch multi_robot_monitor monitor.launch "
      "robot_id:=robot01 mode:=remote &\n"
      "monitor_pid=$!\n"
      "wait \"$monitor_pid\"";

  if (!monitor_process_->start(bash, QStringList() << "-lc" << command)) {
    QMessageBox::warning(this, "Monitor Error",
                         "Failed to start monitor. Check console output.");
    act_monitor_->setChecked(false);
  }
}

void MainWindow::onTopicStatusChanged(const std::string& topic,
                                       SensorStatus status) {
  QString t = QString::fromStdString(topic);

  // Route to appropriate panel
  if (t.startsWith("/FOGimu")) {
    fog_panel_->setStatus(status);
  } else if (t.startsWith("/MEM")) {
    mems_panel_->setStatus(status);
  } else if (t == "/gnss" || t == "/FOGpose" || t == "/GPSpose") {
    gnss_panel_->setStatus(status);
  } else if (t.startsWith("/lslidar") || t == "/scan") {
    lidar_panel_->setStatus(status);
  } else if (t.startsWith("/camera")) {
    camera_panel_->setStatus(status);
  } else if (t.startsWith("/nlink_linktrack")) {
    uwb_panel_->setStatus(status);
  }
}

void MainWindow::setSensorMonitoringEnabled(const QString& sensor, bool enabled) {
  if (!topic_monitor_) return;

  QStringList topics;
  if (sensor == "fog") {
    topics << "/FOGimu" << "/FOGimuRad";
  } else if (sensor == "mems") {
    topics << "/MEMSimu" << "/MEMSimuRad";
  } else if (sensor == "gnss") {
    topics << "/gnss" << "/FOGpose" << "/GPSpose";
  } else if (sensor == "lidar") {
    topics << "/lslidar_point_cloud";
  } else if (sensor == "camera") {
    topics << "/camera/color/image_raw" << "/camera/depth/image_raw";
  } else if (sensor == "uwb") {
    topics << UwbPanel::monitoredTopics();
  }

  for (const auto& topic : topics) {
    topic_monitor_->setEnabled(topic.toStdString(), enabled);
  }
}

void MainWindow::enableSensorGroupForTopic(const QString& topic) {
  if (topic.startsWith("/FOGimu")) {
    setSensorMonitoringEnabled("fog", true);
  } else if (topic.startsWith("/MEMSimu")) {
    setSensorMonitoringEnabled("mems", true);
  } else if (topic == "/gnss" || topic == "/FOGpose" || topic == "/GPSpose") {
    setSensorMonitoringEnabled("gnss", true);
  } else if (topic.startsWith("/lslidar") || topic == "/scan") {
    setSensorMonitoringEnabled("lidar", true);
  } else if (topic.startsWith("/camera")) {
    setSensorMonitoringEnabled("camera", true);
  } else if (topic.startsWith("/nlink_linktrack")) {
    setSensorMonitoringEnabled("uwb", true);
  }
}

void MainWindow::updateRecordingStats(int64_t fileSizeBytes,
                                       double durationSec,
                                       int64_t msgCount) {
  double size_mb = fileSizeBytes / (1024.0 * 1024.0);
  int total_sec = static_cast<int>(durationSec);
  int h = total_sec / 3600;
  int m = (total_sec % 3600) / 60;
  int s = total_sec % 60;
  QString time_str;
  if (h > 0) {
    time_str = QString("%1:%2:%3")
                   .arg(h, 2, 10, QChar('0'))
                   .arg(m, 2, 10, QChar('0'))
                   .arg(s, 2, 10, QChar('0'));
  } else {
    time_str = QString("%1:%2")
                   .arg(m, 2, 10, QChar('0'))
                   .arg(s, 2, 10, QChar('0'));
  }
  rec_details_->setText(
      QString("%1 MB | %2 | %3 msgs")
          .arg(size_mb, 0, 'f', 1)
          .arg(time_str)
          .arg(msgCount));
}

void MainWindow::updateStatusBar() {
  if (!topic_monitor_) return;

  bool all_ok = true;
  bool any_error = false;
  bool any_warning = false;
  bool any_enabled = false;

  for (const auto& t : topic_monitor_->topics()) {
    SensorStatus s = topic_monitor_->status(t);
    switch (s) {
      case SensorStatus::DISABLED: break;
      case SensorStatus::ERROR: any_error = true; all_ok = false; break;
      case SensorStatus::WARNING: any_warning = true; all_ok = false; break;
      case SensorStatus::IDLE: any_enabled = true; all_ok = false; break;
      case SensorStatus::OK: any_enabled = true; break;
    }
    if (s == SensorStatus::ERROR || s == SensorStatus::WARNING) any_enabled = true;
  }

  if (!any_enabled) {
    status_text_->setText("No sensors enabled");
    status_led_->setStyleSheet("background-color: #616161; border-radius: 6px;");
  } else if (all_ok) {
    status_text_->setText("All sensors OK");
    status_led_->setStyleSheet("background-color: #4CAF50; border-radius: 6px;");
  } else if (any_error) {
    status_text_->setText("Sensor error detected");
    status_led_->setStyleSheet("background-color: #F44336; border-radius: 6px;");
  } else if (any_warning) {
    status_text_->setText("Sensor warning");
    status_led_->setStyleSheet("background-color: #FFC107; border-radius: 6px;");
  } else {
    status_text_->setText("Waiting for data...");
    status_led_->setStyleSheet("background-color: #9E9E9E; border-radius: 6px;");
  }
}

void MainWindow::showConfigDialog() {
  QDialog dialog(this);
  dialog.setWindowTitle("DAS Configuration");
  dialog.resize(500, 400);

  auto* form = new QFormLayout(&dialog);

  // FOG port
  auto* fog_port = new QLineEdit(&dialog);
  fog_port->setText("/dev/ttyUSB0");
  form->addRow("FOG IMU Port:", fog_port);

  // MEMS port
  auto* mems_port = new QLineEdit(&dialog);
  mems_port->setText("/dev/ttyUSB1");
  form->addRow("MEMS IMU Port:", mems_port);

  // LiDAR IP
  auto* lidar_ip = new QLineEdit(&dialog);
  lidar_ip->setText("192.168.1.200");
  form->addRow("LiDAR IP:", lidar_ip);

  // Recording dir
  auto* rec_dir = new QLineEdit(&dialog);
  rec_dir->setText("/docker_ws/data");
  form->addRow("Recording Dir:", rec_dir);

  // Max file size
  auto* max_size = new QSpinBox(&dialog);
  max_size->setRange(100, 10000);
  max_size->setValue(2000);
  max_size->setSuffix(" MB");
  form->addRow("Max File Size:", max_size);

  // Compression
  auto* compression = new QComboBox(&dialog);
  compression->addItem("None", "none");
  compression->addItem("LZ4 (fast)", "lz4");
  compression->addItem("BZ2 (compact)", "bz2");
  compression->setCurrentIndex(1);
  form->addRow("Compression:", compression);

  auto* buttons = new QDialogButtonBox(
      QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

  if (dialog.exec() == QDialog::Accepted) {
    // Save values back to config (in a full implementation, persist to YAML)
    statusBar()->showMessage("Configuration updated (session only)", 3000);
  }
}

void MainWindow::showAboutDialog() {
  QMessageBox::about(this, "About DAS GUI",
      "<h3>Multi-Sensor DAS GUI v1.0</h3>"
      "<p>Data Acquisition System for:</p>"
      "<ul>"
      "<li>Fiber Optic Gyro (FOG) IMU</li>"
      "<li>Honeywell MEMS IMU</li>"
      "<li>LeiShen CX Series LiDAR</li>"
      "<li>Orbbec Gemini 335L Stereo Camera</li>"
      "<li>NLink LinkTrack UWB</li>"
      "</ul>"
      "<p>Built with Qt 5.12 and ROS Noetic</p>"
      "<p><i>author:pbj</i></p>");
}

// Memory hook for Claude persistent memory
void MainWindow::writeMemory() {
  // nop — placeholder for future persistent settings
}

}  // namespace das_gui

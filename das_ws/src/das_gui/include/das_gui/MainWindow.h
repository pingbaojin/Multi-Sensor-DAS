// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_MAIN_WINDOW_H
#define DAS_GUI_MAIN_WINDOW_H

#include <QMainWindow>
#include <QToolBar>
#include <QStatusBar>
#include <QAction>
#include <QTimer>
#include <QScrollArea>
#include <QGridLayout>
#include <QStringList>
#include <QMap>

#include "das_gui/SensorPanelWidget.h"
#include "das_gui/SensorProcessManager.h"
#include "das_gui/FogImuPanel.h"
#include "das_gui/MemsImuPanel.h"
#include "das_gui/GnssPanel.h"
#include "das_gui/LiDARPanel.h"
#include "das_gui/CameraPanel.h"
#include "das_gui/UwbPanel.h"
#include "das_gui/TopicMonitor.h"
#include "das_gui/RosBagController.h"

namespace das_gui {

/**
 * @brief Main application window for the DAS GUI.
 *
 * Dashboard layout with collapsible sensor panels arranged in a grid.
 * Toolbar provides per-sensor start/stop, Record, and Config controls.
 * Status bar shows topic health, recording status, and author info.
 *
 * author:pbj
 */
class MainWindow : public QMainWindow {
  Q_OBJECT

public:
  explicit MainWindow(QWidget* parent = nullptr);
  ~MainWindow();

  /** @brief Initialize all ROS subscriptions and the topic monitor. */
  void initRos();

  /** @brief Load configuration and apply to GUI. */
  void loadConfig();

public slots:
  void toggleRecording();
  void toggleMonitor();

private slots:
  void onTopicStatusChanged(const std::string& topic, SensorStatus status);
  void updateRecordingStats(int64_t fileSizeBytes, double durationSec, int64_t msgCount);
  void updateStatusBar();
  void showConfigDialog();
  void showAboutDialog();
  void writeMemory();

  // Recording signal handlers
  void onRecordingStarted(const QString& path);
  void onRecordingStopped();
  void onRecordingError(const QString& msg);
  void onMonitorStarted();
  void onMonitorStopped();
  void onMonitorError(const QString& msg);

private:
  void setupUi();
  void setupToolBar();
  void setupStatusBar();
  void setupCentralWidget();
  void connectSignals();
  void startTfTransforms();
  void stopTfTransforms();
  void setSensorMonitoringEnabled(const QString& sensor, bool enabled);
  void enableSensorGroupForTopic(const QString& topic);

  // Sensor panels
  FogImuPanel* fog_panel_;
  MemsImuPanel* mems_panel_;
  GnssPanel* gnss_panel_;
  LiDARPanel* lidar_panel_;
  CameraPanel* camera_panel_;
  UwbPanel* uwb_panel_;

  // Monitoring & recording
  TopicMonitor* topic_monitor_;
  RosBagController* bag_controller_;

  // TF transform process
  SensorProcessManager* tf_process_;
  SensorProcessManager* monitor_process_;

  // Toolbar actions
  QAction* act_record_;
  QAction* act_monitor_;
  QAction* act_config_;

  // Status bar widgets
  QLabel* status_led_;
  QLabel* status_text_;
  QLabel* rec_status_;
  QLabel* rec_details_;

  // Health timer
  QTimer* status_timer_;
};

}  // namespace das_gui

#endif  // DAS_GUI_MAIN_WINDOW_H

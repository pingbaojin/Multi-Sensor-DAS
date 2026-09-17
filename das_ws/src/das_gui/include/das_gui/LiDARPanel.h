// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_LIDAR_PANEL_H
#define DAS_GUI_LIDAR_PANEL_H

#include "das_gui/SensorPanelWidget.h"
#include "das_gui/SensorProcessManager.h"
#include "das_gui/PointCloudWidget.h"
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <sensor_msgs/PointCloud2.h>

namespace das_gui {

/**
 * @brief LiDAR sensor panel with 2D preview and service-based controls.
 *
 * Subscribes to /lslidar_point_cloud for the 2D preview.
 * Provides driver start/stop, a point-cloud preview, and stream statistics.
 */
class LiDARPanel : public SensorPanelWidget {
  Q_OBJECT

public:
  explicit LiDARPanel(QWidget* parent = nullptr);
  ~LiDARPanel() = default;

  /** @brief Start the LiDAR driver via roslaunch. */
  void startDriver() override;

  /** @brief Stop the LiDAR driver. */
  void stopDriver() override;

  /** @brief Whether the LiDAR driver is running. */
  bool isDriverRunning() const override;

  /** @brief Access the driver process manager. */
  SensorProcessManager* processManager() const { return lidar_process_; }

public slots:
  /** @brief Callback for /lslidar_point_cloud. */
  void onPointCloud(const sensor_msgs::PointCloud2ConstPtr& msg);

private slots:
  void onToggleDriver();
  void onDriverStarted();
  void onDriverStopped();
  void onDriverError(const QString& msg);

private:
  void setupUi();

  PointCloudWidget* pointcloud_widget_;
  QLabel *point_count_, *frame_rate_;

  int64_t point_count_val_ = 0;
  double frame_rate_val_ = 0.0;
  ros::Time last_msg_time_;

  // Driver process management
  SensorProcessManager* lidar_process_;
  QPushButton* btn_start_stop_;
};

}  // namespace das_gui

#endif  // DAS_GUI_LIDAR_PANEL_H

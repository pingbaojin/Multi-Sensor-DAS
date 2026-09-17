// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_FOG_IMU_PANEL_H
#define DAS_GUI_FOG_IMU_PANEL_H

#include "das_gui/SensorPanelWidget.h"
#include "das_gui/SensorProcessManager.h"
#include "das_gui/ImuPlotWidget.h"
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <geometry_msgs/Point.h>

namespace das_gui {

/**
 * @brief Display panel for Fiber Optic Gyro (FOG) IMU data.
 *
 * Shows gyroscope, accelerometer, orientation, and has
 * a mini plot for gyro time-series. A "Plot >>" button
 * opens an expanded plot window.
 */
class FogImuPanel : public SensorPanelWidget {
  Q_OBJECT

public:
  explicit FogImuPanel(QWidget* parent = nullptr);
  ~FogImuPanel() = default;

  /** @brief Start the FOG IMU driver via rosrun. */
  void startDriver() override;

  /** @brief Stop the FOG IMU driver. */
  void stopDriver() override;

  /** @brief Whether the FOG driver is running. */
  bool isDriverRunning() const override;

  /** @brief Access the driver process manager. */
  SensorProcessManager* processManager() const { return fog_process_; }

public slots:
  /** @brief Callback for /FOGimu topic (deg/s gyro). */
  void onFogImu(const sensor_msgs::ImuConstPtr& msg);

  /** @brief Callback for /FOGimuRad topic (rad/s gyro). */
  void onFogImuRad(const sensor_msgs::ImuConstPtr& msg);

  /** @brief Callback for /gnss topic. */
  void onGnss(const sensor_msgs::NavSatFixConstPtr& msg);

  /** @brief Callback for /FOGpose topic. */
  void onFogPose(const geometry_msgs::PointConstPtr& msg);

  /** @brief Callback for /GPSpose topic. */
  void onGpsPose(const geometry_msgs::PointConstPtr& msg);

private slots:
  void openExpandedPlot();
  void onToggleDriver();
  void onDriverStarted();
  void onDriverStopped();
  void onDriverError(const QString& msg);

private:
  void setupUi();
  void updateImuLabels(const sensor_msgs::ImuConstPtr& msg);

  // Data labels
  QLabel *gyro_x_, *gyro_y_, *gyro_z_;
  QLabel *accel_x_, *accel_y_, *accel_z_;
  QLabel *roll_, *pitch_, *yaw_;
  QLabel *fog_lat_, *fog_lon_, *fog_alt_;
  QLabel *gps_lat_, *gps_lon_, *gps_alt_;
  QLabel *gnss_status_;

  // Mini plot
  ImuPlotWidget* mini_plot_;

  // Expanded plot dialog
  QWidget* expanded_dialog_ = nullptr;
  ImuPlotWidget* expanded_gyro_plot_ = nullptr;
  ImuPlotWidget* expanded_accel_plot_ = nullptr;

  // Data counters
  int fog_msg_count_ = 0;

  // Driver process management
  SensorProcessManager* fog_process_;
  QPushButton* btn_start_stop_;
};

}  // namespace das_gui

#endif  // DAS_GUI_FOG_IMU_PANEL_H

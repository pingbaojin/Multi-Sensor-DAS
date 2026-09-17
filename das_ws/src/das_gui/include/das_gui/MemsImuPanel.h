// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_MEMS_IMU_PANEL_H
#define DAS_GUI_MEMS_IMU_PANEL_H

#include "das_gui/SensorPanelWidget.h"
#include "das_gui/SensorProcessManager.h"
#include "das_gui/ImuPlotWidget.h"
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <sensor_msgs/Imu.h>

namespace das_gui {

/**
 * @brief Display panel for Honeywell MEMS IMU data.
 */
class MemsImuPanel : public SensorPanelWidget {
  Q_OBJECT

public:
  explicit MemsImuPanel(QWidget* parent = nullptr);
  ~MemsImuPanel() = default;

  /** @brief Start the MEMS IMU driver via rosrun. */
  void startDriver() override;

  /** @brief Stop the MEMS IMU driver. */
  void stopDriver() override;

  /** @brief Whether the MEMS driver is running. */
  bool isDriverRunning() const override;

  /** @brief Access the driver process manager. */
  SensorProcessManager* processManager() const { return mems_process_; }

public slots:
  /** @brief Callback for /MEMSimu topic (raw deg/s + scaled accel). */
  void onMemsImu(const sensor_msgs::ImuConstPtr& msg);

  /** @brief Callback for /MEMSimuRad topic (axis-remapped, rad/s). */
  void onMemsImuRad(const sensor_msgs::ImuConstPtr& msg);

private slots:
  void openExpandedPlot();
  void onToggleDriver();
  void onDriverStarted();
  void onDriverStopped();
  void onDriverError(const QString& msg);

private:
  void setupUi();
  void updateImuLabels(const sensor_msgs::ImuConstPtr& msg,
                       const QString& suffix = "");

  QLabel *gyro_x_, *gyro_y_, *gyro_z_;
  QLabel *accel_x_, *accel_y_, *accel_z_;
  ImuPlotWidget* mini_plot_;
  QWidget* expanded_dialog_ = nullptr;
  int mems_msg_count_ = 0;

  // Driver process management
  SensorProcessManager* mems_process_;
  QPushButton* btn_start_stop_;
};

}  // namespace das_gui

#endif  // DAS_GUI_MEMS_IMU_PANEL_H

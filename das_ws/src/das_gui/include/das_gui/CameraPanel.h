// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_CAMERA_PANEL_H
#define DAS_GUI_CAMERA_PANEL_H

#include "das_gui/SensorPanelWidget.h"
#include "das_gui/SensorProcessManager.h"
#include "das_gui/ImageViewWidget.h"
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <image_transport/image_transport.h>
#include <image_transport/subscriber_filter.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>

namespace das_gui {

/**
 * @brief Camera panel displaying RGB and depth image streams.
 *
 * Uses image_transport for compressed/uncompressed image delivery.
 * Depth images are color-mapped for visualization.
 */
class CameraPanel : public SensorPanelWidget {
  Q_OBJECT

public:
  explicit CameraPanel(QWidget* parent = nullptr);
  ~CameraPanel();

  /** @brief Initialize image_transport subscribers. Called after ROS init. */
  void initSubscribers();

  /** @brief Start the Camera driver via roslaunch. */
  void startDriver() override;

  /** @brief Stop the Camera driver. */
  void stopDriver() override;

  /** @brief Whether the Camera driver is running. */
  bool isDriverRunning() const override;

  /** @brief Access the driver process manager. */
  SensorProcessManager* processManager() const { return camera_process_; }

public slots:
  /** @brief Callback for RGB image. */
  void onRgbImage(const sensor_msgs::ImageConstPtr& msg);

  /** @brief Callback for depth image. */
  void onDepthImage(const sensor_msgs::ImageConstPtr& msg);

  /** @brief Callback for depth point cloud. */
  void onDepthPoints(const sensor_msgs::PointCloud2ConstPtr& msg);

private slots:
  void onToggleDriver();
  void onDriverStarted();
  void onDriverStopped();
  void onDriverError(const QString& msg);

private:
  void setupUi();

  ImageViewWidget* rgb_view_;
  ImageViewWidget* depth_view_;
  QLabel *fps_rgb_, *fps_depth_, *pc_count_;

  // image_transport subscribers
  image_transport::ImageTransport* it_;
  image_transport::Subscriber sub_rgb_;
  image_transport::Subscriber sub_depth_;

  // FPS tracking
  ros::Time last_rgb_time_;
  ros::Time last_depth_time_;
  int rgb_frame_count_ = 0;
  int depth_frame_count_ = 0;

  // Driver process management
  SensorProcessManager* camera_process_;
  QPushButton* btn_start_stop_;
};

}  // namespace das_gui

#endif  // DAS_GUI_CAMERA_PANEL_H

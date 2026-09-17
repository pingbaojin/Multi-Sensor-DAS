// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_POINT_CLOUD_WIDGET_H
#define DAS_GUI_POINT_CLOUD_WIDGET_H

#include <QWidget>
#include <QImage>
#include <QPixmap>
#include <QMutex>
#include <QPointF>
#include <vector>
#include <sensor_msgs/PointCloud2.h>

namespace das_gui {

/**
 * @brief 2D bird's-eye view widget for LiDAR point clouds.
 *
 * Renders a top-down (X-Y) projection of the point cloud with
 * intensity-based coloring. Uses downsampling and off-screen
 * QPixmap caching for performance.
 */
class PointCloudWidget : public QWidget {
  Q_OBJECT

public:
  explicit PointCloudWidget(QWidget* parent = nullptr);
  ~PointCloudWidget() = default;

  /**
   * @brief Update with new point cloud data (thread-safe).
   * @param msg ROS PointCloud2 message
   */
  void setPointCloud(const sensor_msgs::PointCloud2ConstPtr& msg);

  /** @brief Set display range in meters (radius from origin). */
  void setRange(double range_m) { range_ = range_m; }

  /** @brief Set downsample factor (1 = no downsampling). */
  void setDownsample(int factor) { downsample_ = factor; }

  /** @brief Clear the display. */
  void clear();

signals:
  void pointCountUpdated(int count, double rate_hz);

protected:
  void paintEvent(QPaintEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;

private:
  void rebuildPixmap();
  QPointF worldToPixel(double x, double y) const;

  QPixmap cached_pixmap_;
  QMutex cloud_mutex_;
  bool has_new_data_ = false;

  // Cached point data for rebuilding pixmap
  struct Point2D {
    float x, y;
    uint8_t r, g, b;
  };
  std::vector<Point2D> points_;

  double range_ = 50.0;    // meters
  int downsample_ = 4;     // every Nth point
  double scale_;           // pixels per meter

  // Pan/zoom state
  double pan_x_ = 0.0;
  double pan_y_ = 0.0;
  bool dragging_ = false;
  QPointF last_mouse_pos_;
};

}  // namespace das_gui

#endif  // DAS_GUI_POINT_CLOUD_WIDGET_H

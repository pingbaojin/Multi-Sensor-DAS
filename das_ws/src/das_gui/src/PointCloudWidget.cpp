// Copyright (c) 2024 author:pbj
#include "das_gui/PointCloudWidget.h"
#include <QPainter>
#include <QPen>
#include <QFont>
#include <QWheelEvent>
#include <QMouseEvent>
#include <cmath>
#include <algorithm>
#include <cstring>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace das_gui {

PointCloudWidget::PointCloudWidget(QWidget* parent)
  : QWidget(parent)
{
  setMinimumSize(200, 200);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  setStyleSheet("background-color: #0a0a0a; border: 1px solid #444;");
  setMouseTracking(true);

  // Initial cached pixmap
  cached_pixmap_ = QPixmap(size());
  cached_pixmap_.fill(QColor(10, 10, 10));
}

void PointCloudWidget::setPointCloud(
    const sensor_msgs::PointCloud2ConstPtr& msg) {
  QMutexLocker lock(&cloud_mutex_);

  points_.clear();

  // Direct PointCloud2 field access — no PCL dependency
  // Use sensor_msgs::PointCloud2Iterator for safe field access
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

  // Try to get intensity field (may not exist)
  bool has_intensity = false;
  sensor_msgs::PointCloud2ConstIterator<float> iter_intensity(*msg, "intensity");
  // Check if intensity field actually exists by comparing offsets
  for (const auto& field : msg->fields) {
    if (field.name == "intensity") {
      has_intensity = true;
      break;
    }
  }

  size_t total = msg->height * msg->width;
  if (total == 0) {
    has_new_data_ = true;
    update();
    return;
  }

  points_.reserve(total / downsample_);

  int step = std::max(1, downsample_);
  size_t idx = 0;
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++iter_intensity, ++idx) {
    if (idx % step != 0) continue;

    float x = *iter_x;
    float y = *iter_y;

    // Skip invalid points
    if (!std::isfinite(x) || !std::isfinite(y)) continue;

    // Intensity-based coloring
    uint8_t r = 0, g = 255, b = 0;
    if (has_intensity) {
      float raw = *iter_intensity;
      // Normalize intensity (assume 0-255 range, clamp)
      float intensity = std::min(1.0f, std::max(0.0f, raw / 255.0f));
      if (intensity < 0.5f) {
        float t = intensity * 2.0f;
        r = 0;
        g = static_cast<uint8_t>(t * 255);
        b = static_cast<uint8_t>((1.0f - t) * 255);
      } else {
        float t = (intensity - 0.5f) * 2.0f;
        r = static_cast<uint8_t>(t * 255);
        g = static_cast<uint8_t>((1.0f - t) * 255);
        b = 0;
      }
    }

    points_.push_back({x, y, r, g, b});
  }

  has_new_data_ = true;
  emit pointCountUpdated(static_cast<int>(points_.size()), 0);
  update();
}

void PointCloudWidget::clear() {
  QMutexLocker lock(&cloud_mutex_);
  points_.clear();
  has_new_data_ = true;
  update();
}

void PointCloudWidget::paintEvent(QPaintEvent* event) {
  (void)event;
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing, false);

  if (has_new_data_) {
    rebuildPixmap();
    has_new_data_ = false;
  }

  painter.drawPixmap(0, 0, cached_pixmap_);

  // Draw range rings
  painter.setPen(QPen(QColor(50, 50, 50, 100), 1, Qt::DotLine));
  QPointF center = worldToPixel(0, 0);
  for (double r = range_ / 4; r <= range_; r += range_ / 4) {
    double radius_px = r * scale_;
    if (radius_px < 4000) {
      painter.drawEllipse(center, radius_px, radius_px);
    }
  }

  // Crosshair at origin
  painter.setPen(QPen(QColor(100, 100, 100), 1));
  int cross_size = 10;
  painter.drawLine(static_cast<int>(center.x() - cross_size),
                   static_cast<int>(center.y()),
                   static_cast<int>(center.x() + cross_size),
                   static_cast<int>(center.y()));
  painter.drawLine(static_cast<int>(center.x()),
                   static_cast<int>(center.y() - cross_size),
                   static_cast<int>(center.x()),
                   static_cast<int>(center.y() + cross_size));

  // Range label
  painter.setPen(QColor(150, 150, 150));
  painter.setFont(QFont("Monospace", 8));
  painter.drawText(rect().adjusted(4, 4, -4, -4),
                   Qt::AlignLeft | Qt::AlignBottom,
                   QString("%1 pts | Range: ±%2m")
                       .arg(points_.size())
                       .arg(range_, 0, 'f', 0));
}

void PointCloudWidget::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  cached_pixmap_ = QPixmap(event->size());
  cached_pixmap_.fill(QColor(10, 10, 10));

  double min_dim = std::min(width(), height());
  scale_ = (min_dim * 0.45) / range_;

  {
    QMutexLocker lock(&cloud_mutex_);
    has_new_data_ = true;
  }
  update();
}

void PointCloudWidget::rebuildPixmap() {
  QMutexLocker lock(&cloud_mutex_);
  cached_pixmap_.fill(QColor(10, 10, 10));

  if (points_.empty()) return;

  QPainter painter(&cached_pixmap_);
  painter.setRenderHint(QPainter::Antialiasing, false);

  for (const auto& pt : points_) {
    QPointF px = worldToPixel(pt.x, pt.y);
    painter.setPen(QColor(pt.r, pt.g, pt.b));
    painter.drawPoint(px);
  }
}

QPointF PointCloudWidget::worldToPixel(double x, double y) const {
  double px = (width() / 2.0) + (x * scale_) + pan_x_;
  double py = (height() / 2.0) - (y * scale_) + pan_y_;
  return QPointF(px, py);
}

void PointCloudWidget::wheelEvent(QWheelEvent* event) {
  double delta = event->angleDelta().y() / 120.0;
  double factor = 1.0 + delta * 0.15;
  range_ = std::max(2.0, std::min(500.0, range_ / factor));

  double min_dim = std::min(width(), height());
  scale_ = (min_dim * 0.45) / range_;

  {
    QMutexLocker lock(&cloud_mutex_);
    has_new_data_ = true;
  }
  update();
}

void PointCloudWidget::mousePressEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton) {
    dragging_ = true;
    last_mouse_pos_ = event->localPos();
  }
}

void PointCloudWidget::mouseMoveEvent(QMouseEvent* event) {
  if (dragging_) {
    QPointF delta = event->localPos() - last_mouse_pos_;
    pan_x_ += delta.x();
    pan_y_ += delta.y();
    last_mouse_pos_ = event->localPos();
    {
      QMutexLocker lock(&cloud_mutex_);
      has_new_data_ = true;
    }
    update();
  }
}

void PointCloudWidget::mouseReleaseEvent(QMouseEvent* event) {
  (void)event;
  dragging_ = false;
}

}  // namespace das_gui

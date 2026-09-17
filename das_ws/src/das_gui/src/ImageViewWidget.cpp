// Copyright (c) 2024 author:pbj
#include "das_gui/ImageViewWidget.h"
#include <QPainter>
#include <QPen>
#include <QFont>
#include <opencv2/imgproc/imgproc.hpp>

namespace das_gui {

ImageViewWidget::ImageViewWidget(const QString& title, QWidget* parent)
  : QWidget(parent)
  , title_(title)
{
  setMinimumSize(160, 120);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  setStyleSheet("background-color: #1a1a1a; border: 1px solid #444;");
}

void ImageViewWidget::setImage(const cv::Mat& mat) {
  if (mat.empty()) return;

  cv::Mat display_mat;

  // If single-channel and not 8-bit (e.g. 16-bit depth), normalize to 8-bit
  if (mat.channels() == 1 && mat.depth() != CV_8U) {
    double min_val, max_val;
    cv::minMaxLoc(mat, &min_val, &max_val);
    cv::Mat normalized;
    mat.convertTo(normalized, CV_8UC1, 255.0 / (max_val - min_val + 1e-9),
                  -min_val * 255.0 / (max_val - min_val + 1e-9));
    display_mat = normalized;
  } else {
    display_mat = mat;
  }

  if (apply_colormap_ && display_mat.channels() == 1) {
    // Apply JET colormap to depth image
    cv::Mat color_mat;
    cv::applyColorMap(display_mat, color_mat, cv::COLORMAP_JET);
    display_mat = color_mat;
  }

  // Convert cv::Mat to QImage
  QImage::Format format;
  if (display_mat.channels() == 3) {
    format = QImage::Format_RGB888;
    cv::cvtColor(display_mat, display_mat, cv::COLOR_BGR2RGB);
  } else if (display_mat.channels() == 1) {
    format = QImage::Format_Grayscale8;
  } else if (display_mat.channels() == 4) {
    format = QImage::Format_RGBA8888;
  } else {
    return;
  }

  QImage img(display_mat.data, display_mat.cols, display_mat.rows,
             static_cast<int>(display_mat.step), format);

  {
    QMutexLocker lock(&pixmap_mutex_);
    pixmap_ = QPixmap::fromImage(img.copy());  // Deep copy: ROS owns the cv::Mat
    has_new_frame_ = true;
  }

  update();  // Schedule a repaint
}

void ImageViewWidget::setFps(double fps) {
  fps_ = fps;
}

void ImageViewWidget::paintEvent(QPaintEvent* event) {
  (void)event;
  QPainter painter(this);
  painter.setRenderHint(QPainter::SmoothPixmapTransform, true);

  QMutexLocker lock(&pixmap_mutex_);
  if (pixmap_.isNull()) {
    // No image yet — draw placeholder
    painter.fillRect(rect(), QColor(30, 30, 30));
    painter.setPen(QColor(100, 100, 100));
    painter.setFont(QFont("Monospace", 10));
    painter.drawText(rect(), Qt::AlignCenter, "No Image");
    return;
  }

  // Scale pixmap to fit, maintaining aspect ratio
  QRect target_rect = rect().adjusted(2, 2, -2, -2);
  QSize scaled = pixmap_.size().scaled(target_rect.size(), Qt::KeepAspectRatio);
  QRect draw_rect(
    target_rect.center().x() - scaled.width() / 2,
    target_rect.center().y() - scaled.height() / 2,
    scaled.width(), scaled.height()
  );

  painter.drawPixmap(draw_rect, pixmap_);
  has_new_frame_ = false;

  // Draw title overlay
  painter.setPen(QPen(QColor(255, 255, 255, 180)));
  painter.setFont(QFont("Monospace", 9));
  painter.drawText(rect().adjusted(4, 4, -4, -4), Qt::AlignLeft | Qt::AlignTop,
                   title_);

  // Draw FPS
  if (fps_ > 0.0) {
    painter.setPen(QPen(QColor(0, 255, 0, 200)));
    painter.setFont(QFont("Monospace", 8));
    painter.drawText(rect().adjusted(4, 4, -4, -4),
                     Qt::AlignRight | Qt::AlignTop,
                     QString("%1 FPS").arg(fps_, 0, 'f', 1));
  }
}

}  // namespace das_gui

// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_IMAGE_VIEW_WIDGET_H
#define DAS_GUI_IMAGE_VIEW_WIDGET_H

#include <QWidget>
#include <QImage>
#include <QPixmap>
#include <QMutex>
#include <opencv2/core/core.hpp>

namespace das_gui {

/**
 * @brief Widget that displays a cv::Mat image using QPainter.
 *
 * Maintains aspect ratio. Thread-safe image update from ROS callbacks.
 * Throttles rendering — skips frames if the previous hasn't been painted yet.
 */
class ImageViewWidget : public QWidget {
  Q_OBJECT

public:
  explicit ImageViewWidget(const QString& title = "Image",
                           QWidget* parent = nullptr);
  ~ImageViewWidget() = default;

  /** @brief Update the displayed image (thread-safe). */
  void setImage(const cv::Mat& mat);

  /** @brief Set a title overlay text. */
  void setTitle(const QString& title) { title_ = title; update(); }

  /** @brief Set FPS overlay text. */
  void setFps(double fps);

  /** @brief Set whether to apply a colormap (for depth images). */
  void setApplyColormap(bool apply) { apply_colormap_ = apply; }

  /** @brief Minimum size hint for layout. */
  QSize minimumSizeHint() const override { return QSize(160, 120); }
  QSize sizeHint() const override { return QSize(320, 240); }

protected:
  void paintEvent(QPaintEvent* event) override;

private:
  QString title_;
  QPixmap pixmap_;
  QMutex pixmap_mutex_;
  bool has_new_frame_ = false;
  bool apply_colormap_ = false;
  double fps_ = 0.0;
};

}  // namespace das_gui

#endif  // DAS_GUI_IMAGE_VIEW_WIDGET_H

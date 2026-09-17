// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_IMU_PLOT_WIDGET_H
#define DAS_GUI_IMU_PLOT_WIDGET_H

#include <QWidget>
#include <qwt_plot.h>
#include <qwt_plot_curve.h>
#include <qwt_plot_grid.h>
#include <qwt_scale_draw.h>
#include <deque>
#include <QPointF>
#include <QTimer>
#include <QMutex>

namespace das_gui {

/**
 * @brief Scrolling time-series plot widget for IMU data.
 *
 * Maintains a circular buffer of data points and renders
 * up to 3 curves (X/Y/Z) with auto-scaling. Uses QwtPlot.
 *
 * Data is pushed from ROS callbacks. Rendering is throttled
 * to ~30 Hz via a QTimer to avoid overloading the GUI thread.
 */
class ImuPlotWidget : public QWidget {
  Q_OBJECT

public:
  enum Channel { CH_X = 0, CH_Y = 1, CH_Z = 2 };

  explicit ImuPlotWidget(const QString& title = "IMU Plot",
                         QWidget* parent = nullptr);
  ~ImuPlotWidget();

  /**
   * @brief Configure the plot appearance.
   * @param window_sec Time window in seconds
   * @param y_label Y-axis label
   * @param colors Three QColors for X/Y/Z curves
   */
  void configure(double window_sec = 10.0,
                 const QString& y_label = "Value",
                 const QColor& colorX = Qt::red,
                 const QColor& colorY = Qt::green,
                 const QColor& colorZ = Qt::blue);

  /** @brief Push a new data point (thread-safe). Called from ROS callbacks. */
  void pushData(double x, double y, double z, double timestamp_sec);

  /** @brief Clear all data. */
  void clear();

  /** @brief Get the QwtPlot for advanced customization. */
  QwtPlot* plot() { return plot_; }

public slots:
  /** @brief Trigger a plot refresh. Called by internal timer. */
  void refreshPlot();

private:
  QwtPlot* plot_;
  QwtPlotCurve* curves_[3];
  QwtPlotGrid* grid_;

  // Circular buffers for X/Y/Z channels
  std::deque<double> buffer_t_;
  std::deque<double> buffer_x_;
  std::deque<double> buffer_y_;
  std::deque<double> buffer_z_;

  QTimer* render_timer_;
  QMutex data_mutex_;
  double window_sec_ = 10.0;
};

}  // namespace das_gui

#endif  // DAS_GUI_IMU_PLOT_WIDGET_H

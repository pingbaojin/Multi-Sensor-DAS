// Copyright (c) 2024 author:pbj
#include "das_gui/ImuPlotWidget.h"
#include <QVBoxLayout>
#include <QPen>
#include <qwt_scale_engine.h>
#include <qwt_legend.h>

namespace das_gui {

ImuPlotWidget::ImuPlotWidget(const QString& title, QWidget* parent)
  : QWidget(parent)
{
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);

  plot_ = new QwtPlot(this);
  plot_->setCanvasBackground(Qt::black);
  plot_->setMinimumHeight(120);

  // Grid
  grid_ = new QwtPlotGrid();
  grid_->setPen(QPen(QColor(60, 60, 60), 1, Qt::DotLine));
  grid_->attach(plot_);

  // Create 3 curves for X/Y/Z
  static const char* channel_names[] = {"X", "Y", "Z"};
  static const Qt::GlobalColor default_colors[] = {Qt::red, Qt::green, Qt::blue};

  for (int i = 0; i < 3; ++i) {
    curves_[i] = new QwtPlotCurve();
    curves_[i]->setPen(QPen(default_colors[i], 1.5));
    curves_[i]->setTitle(channel_names[i]);
    curves_[i]->setRenderHint(QwtPlotItem::RenderAntialiased, true);
    curves_[i]->attach(plot_);
  }

  // Legend
  auto* legend = new QwtLegend();
  legend->setDefaultItemMode(QwtLegendData::Checkable);
  plot_->insertLegend(legend, QwtPlot::BottomLegend);

  // Default config
  configure(10.0, "Value", Qt::red, Qt::green, Qt::blue);

  // Render timer — throttle to ~30 Hz
  render_timer_ = new QTimer(this);
  render_timer_->setTimerType(Qt::PreciseTimer);
  connect(render_timer_, &QTimer::timeout, this, &ImuPlotWidget::refreshPlot);
  render_timer_->start(33);  // ~30 Hz

  layout->addWidget(plot_);
}

ImuPlotWidget::~ImuPlotWidget() {
  render_timer_->stop();
}

void ImuPlotWidget::configure(double window_sec, const QString& y_label,
                               const QColor& colorX, const QColor& colorY,
                               const QColor& colorZ) {
  window_sec_ = window_sec;

  plot_->setAxisTitle(QwtPlot::xBottom, "Time (s)");
  plot_->setAxisTitle(QwtPlot::yLeft, y_label);
  plot_->setAxisScale(QwtPlot::xBottom, -window_sec_, 0.0);

  curves_[0]->setPen(QPen(colorX, 1.5));
  curves_[1]->setPen(QPen(colorY, 1.5));
  curves_[2]->setPen(QPen(colorZ, 1.5));
}

void ImuPlotWidget::pushData(double x, double y, double z, double timestamp_sec) {
  QMutexLocker lock(&data_mutex_);

  buffer_t_.push_back(timestamp_sec);
  buffer_x_.push_back(x);
  buffer_y_.push_back(y);
  buffer_z_.push_back(z);

  // Trim to window
  double cutoff = timestamp_sec - window_sec_ * 1.2;  // 20% over to handle gaps
  while (!buffer_t_.empty() && buffer_t_.front() < cutoff) {
    buffer_t_.pop_front();
    buffer_x_.pop_front();
    buffer_y_.pop_front();
    buffer_z_.pop_front();
  }
}

void ImuPlotWidget::refreshPlot() {
  QMutexLocker lock(&data_mutex_);

  if (buffer_t_.empty()) return;

  size_t N = buffer_t_.size();
  double now = buffer_t_.back();
  double t_min = now - window_sec_;

  // Build QVector from deque data
  QVector<QPointF> points_x, points_y, points_z;
  points_x.reserve(static_cast<int>(N));
  points_y.reserve(static_cast<int>(N));
  points_z.reserve(static_cast<int>(N));

  for (size_t i = 0; i < N; ++i) {
    double t_rel = buffer_t_[i] - now;  // Relative time (0 = now)
    points_x.append(QPointF(t_rel, buffer_x_[i]));
    points_y.append(QPointF(t_rel, buffer_y_[i]));
    points_z.append(QPointF(t_rel, buffer_z_[i]));
  }

  // Update curves
  curves_[0]->setSamples(points_x);
  curves_[1]->setSamples(points_y);
  curves_[2]->setSamples(points_z);

  // Update X axis range
  plot_->setAxisScale(QwtPlot::xBottom, -window_sec_, 0.0);

  // Auto-scale Y axis
  plot_->replot();
}

void ImuPlotWidget::clear() {
  QMutexLocker lock(&data_mutex_);
  buffer_t_.clear();
  buffer_x_.clear();
  buffer_y_.clear();
  buffer_z_.clear();

  QVector<QPointF> empty;
  for (int i = 0; i < 3; ++i) {
    curves_[i]->setSamples(empty);
  }
  plot_->replot();
}

}  // namespace das_gui

// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_SENSOR_PANEL_WIDGET_H
#define DAS_GUI_SENSOR_PANEL_WIDGET_H

#include <QGroupBox>
#include <QVBoxLayout>
#include <QLabel>
#include <QString>
#include <QTimer>
#include "das_gui/TopicMonitor.h"

namespace das_gui {

/**
 * @brief Base class for collapsible sensor display panels.
 *
 * Provides a header with a status LED, collapse/expand button,
 * and a content area for sensor-specific widgets.
 */
class SensorPanelWidget : public QGroupBox {
  Q_OBJECT

public:
  explicit SensorPanelWidget(const QString& title, QWidget* parent = nullptr);
  ~SensorPanelWidget() = default;

  /** @brief Update the panel's status LED color. */
  void setStatus(SensorStatus status);

  /** @brief Set the status text shown in the panel header. */
  void setStatusText(const QString& text);

  /** @brief Set whether the panel is collapsible. */
  void setCollapsible(bool collapsible);

  /** @brief Get the content layout (add your widgets here). */
  QVBoxLayout* contentLayout() { return content_layout_; }

  /** @brief Access to status label for custom text updates. */
  QLabel* statusLabel() { return status_label_; }

  /** @brief Start the sensor driver. Override in panels with drivers. */
  virtual void startDriver() {}

  /** @brief Stop the sensor driver. Override in panels with drivers. */
  virtual void stopDriver() {}

  /** @brief Whether the driver process is running. */
  virtual bool isDriverRunning() const { return false; }

protected:
  /** @brief Notify the health monitor that a message was received. */
  void notifyTopic(const QString& topic);

  void mouseDoubleClickEvent(QMouseEvent* event) override;

signals:
  /** @brief Emitted whenever one of this panel's ROS topics receives data. */
  void topicMessageReceived(const QString& topic);

private:
  QVBoxLayout* main_layout_;
  QWidget* header_widget_;
  QLabel* led_label_;
  QLabel* title_label_;
  QLabel* status_label_;
  QVBoxLayout* content_layout_;
  QWidget* content_widget_;
  bool collapsed_ = false;
  bool collapsible_ = true;
};

}  // namespace das_gui

#endif  // DAS_GUI_SENSOR_PANEL_WIDGET_H

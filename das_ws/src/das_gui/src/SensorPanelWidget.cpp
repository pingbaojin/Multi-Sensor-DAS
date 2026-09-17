// Copyright (c) 2024 author:pbj
#include "das_gui/SensorPanelWidget.h"
#include <QHBoxLayout>
#include <QMouseEvent>
#include <QStyle>
#include <QFont>

namespace das_gui {

SensorPanelWidget::SensorPanelWidget(const QString& title, QWidget* parent)
  : QGroupBox(title, parent)
{
  main_layout_ = new QVBoxLayout(this);
  main_layout_->setContentsMargins(4, 4, 4, 4);
  main_layout_->setSpacing(2);

  // --- Header widget with LED and status ---
  header_widget_ = new QWidget(this);
  auto* header_layout = new QHBoxLayout(header_widget_);
  header_layout->setContentsMargins(0, 0, 0, 0);
  header_layout->setSpacing(4);

  // Status LED (colored circle rendered via stylesheet)
  led_label_ = new QLabel(this);
  led_label_->setFixedSize(10, 10);

  // Title
  title_label_ = new QLabel(title, this);
  QFont bold_font = title_label_->font();
  bold_font.setBold(true);
  title_label_->setFont(bold_font);

  // Status text
  status_label_ = new QLabel("Idle", this);
  status_label_->setStyleSheet("color: gray; font-size: 11px;");

  // Both status widgets must exist before setStatus() updates them.
  setStatus(SensorStatus::DISABLED);

  header_layout->addWidget(led_label_);
  header_layout->addWidget(title_label_, 1);
  header_layout->addWidget(status_label_);

  main_layout_->addWidget(header_widget_);

  // --- Collapsible content area ---
  content_widget_ = new QWidget(this);
  content_layout_ = new QVBoxLayout(content_widget_);
  content_layout_->setContentsMargins(2, 2, 2, 2);
  content_layout_->setSpacing(4);

  main_layout_->addWidget(content_widget_, 1);

  // Style the group box
  setFlat(false);
  setCheckable(false);
  setStyleSheet(
    "QGroupBox { border: 1px solid #ccc; border-radius: 4px; margin-top: 8px; padding-top: 12px; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 3px; }"
  );
}

void SensorPanelWidget::setStatus(SensorStatus status) {
  switch (status) {
    case SensorStatus::DISABLED:
      led_label_->setStyleSheet(
          "background-color: #616161; border-radius: 5px; min-width: 10px; min-height: 10px;");
      status_label_->setText("Disabled");
      break;
    case SensorStatus::OK:
      led_label_->setStyleSheet(
          "background-color: #4CAF50; border-radius: 5px; min-width: 10px; min-height: 10px;");
      break;
    case SensorStatus::WARNING:
      led_label_->setStyleSheet(
          "background-color: #FFC107; border-radius: 5px; min-width: 10px; min-height: 10px;");
      break;
    case SensorStatus::ERROR:
      led_label_->setStyleSheet(
          "background-color: #F44336; border-radius: 5px; min-width: 10px; min-height: 10px;");
      break;
    case SensorStatus::IDLE:
    default:
      led_label_->setStyleSheet(
          "background-color: #9E9E9E; border-radius: 5px; min-width: 10px; min-height: 10px;");
      break;
  }
}

void SensorPanelWidget::setStatusText(const QString& text) {
  status_label_->setText(text);
}

void SensorPanelWidget::setCollapsible(bool collapsible) {
  collapsible_ = collapsible;
}

void SensorPanelWidget::notifyTopic(const QString& topic) {
  emit topicMessageReceived(topic);
}

void SensorPanelWidget::mouseDoubleClickEvent(QMouseEvent* event) {
  if (!collapsible_) {
    QGroupBox::mouseDoubleClickEvent(event);
    return;
  }

  collapsed_ = !collapsed_;
  content_widget_->setVisible(!collapsed_);
  QGroupBox::mouseDoubleClickEvent(event);
}

}  // namespace das_gui

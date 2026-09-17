// Copyright (c) 2024 author:pbj
#include "das_gui/TopicMonitor.h"
#include <QDebug>

namespace das_gui {

TopicMonitor::TopicMonitor(QObject* parent)
  : QObject(parent)
  , timer_(new QTimer(this))
{
  connect(timer_, &QTimer::timeout, this, &TopicMonitor::checkHealth);
}

TopicMonitor::~TopicMonitor() {
  stop();
}

void TopicMonitor::registerTopic(const std::string& topic, double expected_hz,
                                  double timeout_sec) {
  QString key = QString::fromStdString(topic);
  TopicState& state = topics_[key];
  state.topic = topic;
  state.expected_hz = expected_hz;
  state.timeout_sec = timeout_sec;
  state.enabled = false;
  state.current_status = SensorStatus::DISABLED;
  qDebug() << "TopicMonitor: registered" << topic.c_str()
           << "expected_hz:" << expected_hz << "timeout:" << timeout_sec;
}

void TopicMonitor::setEnabled(const std::string& topic, bool enabled) {
  auto it = topics_.find(QString::fromStdString(topic));
  if (it == topics_.end() || it->enabled == enabled) return;

  it->enabled = enabled;
  it->enabled_time = enabled ? ros::Time::now() : ros::Time();
  it->last_msg_time = ros::Time();
  it->msg_count = 0;
  it->measured_hz = 0.0;
  it->current_status = enabled ? SensorStatus::IDLE : SensorStatus::DISABLED;
  emit statusChanged(it->topic, it->current_status);
}

bool TopicMonitor::isEnabled(const std::string& topic) const {
  auto it = topics_.find(QString::fromStdString(topic));
  return it != topics_.end() && it->enabled;
}

void TopicMonitor::heartbeat(const std::string& topic) {
  QString key = QString::fromStdString(topic);
  auto it = topics_.find(key);
  if (it == topics_.end()) return;

  // Data from a driver started outside this GUI enables monitoring too.
  if (!it->enabled) {
    it->enabled = true;
    it->enabled_time = ros::Time::now();
    it->current_status = SensorStatus::IDLE;
  }

  it->last_msg_time = ros::Time::now();
  it->msg_count++;

  // Promote from IDLE to OK on first message
  if (it->current_status == SensorStatus::IDLE) {
    it->current_status = SensorStatus::OK;
    emit statusChanged(topic, SensorStatus::OK);
  }
}

void TopicMonitor::start(int interval_ms) {
  start_time_ = ros::Time::now();
  timer_->start(interval_ms);
}

void TopicMonitor::stop() {
  timer_->stop();
}

SensorStatus TopicMonitor::status(const std::string& topic) const {
  QString key = QString::fromStdString(topic);
  auto it = topics_.find(key);
  if (it == topics_.end()) return SensorStatus::DISABLED;
  return it->current_status;
}

std::vector<std::string> TopicMonitor::topics() const {
  std::vector<std::string> result;
  for (auto it = topics_.begin(); it != topics_.end(); ++it) {
    result.push_back(it->topic);
  }
  return result;
}

double TopicMonitor::lastMessageAge(const std::string& topic) const {
  QString key = QString::fromStdString(topic);
  auto it = topics_.find(key);
  if (it == topics_.end() || it->last_msg_time.isZero()) return -1.0;
  return (ros::Time::now() - it->last_msg_time).toSec();
}

void TopicMonitor::checkHealth() {
  ros::Time now = ros::Time::now();
  double elapsed = (now - start_time_).toSec();
  if (elapsed < 1.0) return;  // Wait 1 second before first check

  for (auto it = topics_.begin(); it != topics_.end(); ++it) {
    if (!it->enabled) continue;

    SensorStatus prev = it->current_status;
    double enabled_elapsed = (now - it->enabled_time).toSec();

    if (it->last_msg_time.isZero()) {
      // No message ever received
      if (enabled_elapsed > it->timeout_sec) {
        it->current_status = SensorStatus::ERROR;
      }
    } else {
      double age = (now - it->last_msg_time).toSec();

      if (age > it->timeout_sec) {
        it->current_status = SensorStatus::ERROR;
      } else if (it->expected_hz > 0.0) {
        // Check if rate is significantly low
        double measured = enabled_elapsed > 0.0
            ? it->msg_count / enabled_elapsed : 0.0;
        it->measured_hz = measured;
        if (measured < it->expected_hz * 0.5) {
          it->current_status = SensorStatus::WARNING;
        } else {
          it->current_status = SensorStatus::OK;
        }
      } else {
        it->current_status = SensorStatus::OK;
      }
    }

    if (it->current_status != prev) {
      emit statusChanged(it->topic, it->current_status);
    }
  }
}

}  // namespace das_gui

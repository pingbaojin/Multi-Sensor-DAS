// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_TOPIC_MONITOR_H
#define DAS_GUI_TOPIC_MONITOR_H

#include <QObject>
#include <QTimer>
#include <QMap>
#include <QString>
#include <ros/ros.h>
#include <string>
#include <vector>

namespace das_gui {

/**
 * @brief Sensor health status levels.
 */
enum class SensorStatus {
  DISABLED,   // Sensor is not enabled; excluded from health checks
  IDLE,       // Enabled, waiting for first message
  OK,         // Data flowing normally
  WARNING,    // Data rate low / intermittent
  ERROR       // No data for timeout period
};

/**
 * @brief Monitors topic health: checks that expected topics
 * are publishing and messages arrive within timeout periods.
 */
class TopicMonitor : public QObject {
  Q_OBJECT

public:
  explicit TopicMonitor(QObject* parent = nullptr);
  ~TopicMonitor();

  /**
   * @brief Register a topic to monitor.
   * @param topic ROS topic name
   * @param expected_hz Expected message rate (Hz), 0 for "any rate OK"
   * @param timeout_sec Seconds without message before status goes ERROR
   */
  void registerTopic(const std::string& topic, double expected_hz = 0.0,
                     double timeout_sec = 5.0);

  /** @brief Enable or disable health checking for a topic. */
  void setEnabled(const std::string& topic, bool enabled);

  /** @brief Whether a registered topic participates in health checks. */
  bool isEnabled(const std::string& topic) const;

  /** @brief Record that a message was received on a topic. */
  void heartbeat(const std::string& topic);

  /** @brief Start periodic health checking. */
  void start(int interval_ms = 1000);

  /** @brief Stop periodic health checking. */
  void stop();

  /** @brief Get current status for a topic. */
  SensorStatus status(const std::string& topic) const;

  /** @brief Get all registered topic names. */
  std::vector<std::string> topics() const;

  /** @brief Get time since last message in seconds. */
  double lastMessageAge(const std::string& topic) const;

signals:
  void statusChanged(const std::string& topic, SensorStatus status);

private slots:
  void checkHealth();

private:
  struct TopicState {
    std::string topic;
    double expected_hz = 0.0;
    double timeout_sec = 5.0;
    bool enabled = false;
    ros::Time enabled_time;
    ros::Time last_msg_time;
    SensorStatus current_status = SensorStatus::DISABLED;
    int msg_count = 0;
    double measured_hz = 0.0;
  };

  QMap<QString, TopicState> topics_;
  QTimer* timer_;
  ros::Time start_time_;
};

}  // namespace das_gui

#endif  // DAS_GUI_TOPIC_MONITOR_H

// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_UWB_PANEL_H
#define DAS_GUI_UWB_PANEL_H

#include "das_gui/SensorPanelWidget.h"
#include "das_gui/SensorProcessManager.h"

#include <QLabel>
#include <QPushButton>
#include <QStringList>
#include <QMap>
#include <QList>
#include <QTableWidget>
#include <ros/ros.h>
#include <topic_tools/shape_shifter.h>
#include <nlink_parser/LinktrackAnchorframe0.h>
#include <nlink_parser/LinktrackNodeframe1.h>
#include <nlink_parser/LinktrackNodeframe2.h>
#include <nlink_parser/LinktrackNodeframe3.h>
#include <nlink_parser/LinktrackNodeframe4.h>
#include <nlink_parser/LinktrackNodeframe5.h>
#include <nlink_parser/LinktrackTagframe0.h>

namespace das_gui {

/**
 * @brief UWB LinkTrack panel backed by NLinkROS/nlink_parser.
 *
 * Starts the existing nlink_parser linktrack.launch and monitors LinkTrack
 * Generic subscriptions cover frame types without a dedicated view, while
 * the common ranging and pose frames are decoded into a persistent table.
 */
class UwbPanel : public SensorPanelWidget {
  Q_OBJECT

public:
  explicit UwbPanel(QWidget* parent = nullptr);
  ~UwbPanel() = default;

  /** @brief Initialize generic UWB topic subscribers after ROS init. */
  void initSubscribers(ros::NodeHandle& nh);

  /** @brief Topics published by NLinkROS linktrack.launch. */
  static QStringList monitoredTopics();

  /** @brief Start the UWB driver via roslaunch. */
  void startDriver() override;

  /** @brief Stop the UWB driver. */
  void stopDriver() override;

  /** @brief Whether the UWB driver is running. */
  bool isDriverRunning() const override;

  /** @brief Access the driver process manager. */
  SensorProcessManager* processManager() const { return uwb_process_; }

public slots:
  void onUwbMessage(const QString& topic);
  void onTagFrame0(const nlink_parser::LinktrackTagframe0ConstPtr& msg);
  void onNodeFrame1(const nlink_parser::LinktrackNodeframe1ConstPtr& msg);
  void onNodeFrame2(const nlink_parser::LinktrackNodeframe2ConstPtr& msg);
  void onNodeFrame3(const nlink_parser::LinktrackNodeframe3ConstPtr& msg);
  void onNodeFrame4(const nlink_parser::LinktrackNodeframe4ConstPtr& msg);
  void onNodeFrame5(const nlink_parser::LinktrackNodeframe5ConstPtr& msg);
  void onAnchorFrame0(const nlink_parser::LinktrackAnchorframe0ConstPtr& msg);

private slots:
  void onToggleDriver();
  void onDriverStarted();
  void onDriverStopped();
  void onDriverError(const QString& msg);

private:
  void setupUi();
  void subscribeTopic(ros::NodeHandle& nh, const QString& topic);
  void updateMessageStats(const QString& topic);
  int ensureTableRow(const QString& key,
                     const QString& type,
                     const QString& id);
  void updateTableRow(const QString& key,
                      const QString& type,
                      const QString& id,
                      const QString& position = QString(),
                      const QString& distance = QString(),
                      const QString& voltage = QString(),
                      const QString& rssi = QString(),
                      const QString& source = QString());
  QString shortTopicName(const QString& topic) const;
  void updateTopicSummary();

  SensorProcessManager* uwb_process_;
  QPushButton* btn_start_stop_;
  QLabel* launch_label_;
  QLabel* last_topic_;
  QLabel* message_count_;
  QLabel* frame_rate_;
  QLabel* topic_summary_;
  QTableWidget* node_table_;
  QMap<QString, int> table_rows_;

  QList<ros::Subscriber> subscribers_;
  QMap<QString, qint64> topic_counts_;
  qint64 total_messages_ = 0;
  double frame_rate_val_ = 0.0;
  ros::Time last_msg_time_;
};

}  // namespace das_gui

#endif  // DAS_GUI_UWB_PANEL_H

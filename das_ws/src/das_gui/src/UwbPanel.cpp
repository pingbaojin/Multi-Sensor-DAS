// Copyright (c) 2024 author:pbj
#include "das_gui/UwbPanel.h"

#include <QDebug>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QMetaObject>
#include <QStandardPaths>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace das_gui {
namespace {

QString vec3Text(const boost::array<float, 3>& values) {
  return QString("(%1, %2, %3)")
      .arg(values[0], 0, 'f', 3)
      .arg(values[1], 0, 'f', 3)
      .arg(values[2], 0, 'f', 3);
}

QString distanceArrayText(const boost::array<float, 8>& values) {
  QStringList parts;
  for (int i = 0; i < 8; ++i) {
    if (values[i] > 0.001f) {
      parts << QString("A%1:%2m").arg(i).arg(values[i], 0, 'f', 2);
    }
  }
  return parts.isEmpty() ? "--" : parts.join("  ");
}

bool hasRangeInfo(float distance, float fp_rssi, float rx_rssi) {
  return (std::isfinite(distance) && distance > 0.001f) ||
         (std::isfinite(fp_rssi) && std::abs(fp_rssi) > 0.001f) ||
         (std::isfinite(rx_rssi) && std::abs(rx_rssi) > 0.001f);
}

}  // namespace

UwbPanel::UwbPanel(QWidget* parent)
  : SensorPanelWidget("UWB (NLink LinkTrack)", parent)
  , uwb_process_(new SensorProcessManager("UWB", this))
{
  setupUi();

  connect(uwb_process_, &SensorProcessManager::started,
          this, &UwbPanel::onDriverStarted);
  connect(uwb_process_, &SensorProcessManager::stopped,
          this, &UwbPanel::onDriverStopped);
  connect(uwb_process_, &SensorProcessManager::errorOccurred,
          this, &UwbPanel::onDriverError);
}

QStringList UwbPanel::monitoredTopics() {
  return {
    "/nlink_linktrack_tagframe0",
    "/nlink_linktrack_anchorframe0",
    "/nlink_linktrack_nodeframe0",
    "/nlink_linktrack_nodeframe1",
    "/nlink_linktrack_nodeframe2",
    "/nlink_linktrack_nodeframe3",
    "/nlink_linktrack_nodeframe4",
    "/nlink_linktrack_nodeframe5",
    "/nlink_linktrack_nodeframe6"
  };
}

void UwbPanel::setupUi() {
  auto* layout = contentLayout();

  auto* driver_ctrl = new QHBoxLayout();
  btn_start_stop_ = new QPushButton("Start UWB", this);
  btn_start_stop_->setCheckable(true);
  btn_start_stop_->setMinimumHeight(28);
  btn_start_stop_->setStyleSheet(
      "QPushButton { background-color: #444; font-weight: bold; } "
      "QPushButton:checked { background-color: #c0392b; color: white; }");
  btn_start_stop_->setToolTip("Start/Stop NLinkROS linktrack.launch");
  connect(btn_start_stop_, &QPushButton::clicked,
          this, &UwbPanel::onToggleDriver);
  driver_ctrl->addWidget(btn_start_stop_);
  driver_ctrl->addStretch();
  layout->addLayout(driver_ctrl);

  launch_label_ = new QLabel("Launch: nlink_parser/linktrack.launch", this);
  launch_label_->setStyleSheet("color: #666; font-size: 11px;");
  layout->addWidget(launch_label_);

  auto* stats_layout = new QHBoxLayout();
  message_count_ = new QLabel("Msgs: 0", this);
  frame_rate_ = new QLabel("Rate: 0 Hz", this);
  stats_layout->addWidget(message_count_);
  stats_layout->addWidget(frame_rate_);
  stats_layout->addStretch();
  layout->addLayout(stats_layout);

  last_topic_ = new QLabel("Last topic: --", this);
  topic_summary_ = new QLabel("Topics: waiting for LinkTrack data", this);
  topic_summary_->setWordWrap(true);
  topic_summary_->setStyleSheet("color: #555; font-size: 11px;");
  layout->addWidget(last_topic_);
  layout->addWidget(topic_summary_);

  node_table_ = new QTableWidget(0, 7, this);
  node_table_->setHorizontalHeaderLabels(
      {"Type", "ID", "Position (m)", "Distance (m)", "Voltage (V)",
       "RSSI", "Source"});
  node_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  node_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  node_table_->setSelectionMode(QAbstractItemView::SingleSelection);
  node_table_->setAlternatingRowColors(true);
  node_table_->setShowGrid(false);
  node_table_->verticalHeader()->setVisible(false);
  node_table_->horizontalHeader()->setStretchLastSection(true);
  node_table_->horizontalHeader()->setSectionResizeMode(
      0, QHeaderView::ResizeToContents);
  node_table_->horizontalHeader()->setSectionResizeMode(
      1, QHeaderView::ResizeToContents);
  node_table_->horizontalHeader()->setSectionResizeMode(
      2, QHeaderView::Stretch);
  node_table_->horizontalHeader()->setSectionResizeMode(
      3, QHeaderView::Stretch);
  node_table_->horizontalHeader()->setSectionResizeMode(
      4, QHeaderView::ResizeToContents);
  node_table_->horizontalHeader()->setSectionResizeMode(
      5, QHeaderView::ResizeToContents);
  node_table_->horizontalHeader()->setSectionResizeMode(
      6, QHeaderView::Stretch);
  node_table_->setMinimumHeight(150);
  node_table_->setToolTip(
      "Only nodes, tags, and anchors that have supplied data are shown. "
      "Rows remain visible after the last update.");
  layout->addWidget(node_table_, 1);
}

void UwbPanel::initSubscribers(ros::NodeHandle& nh) {
  subscribers_.clear();
  for (const QString& topic : monitoredTopics()) {
    if (topic == "/nlink_linktrack_tagframe0" ||
        topic == "/nlink_linktrack_anchorframe0" ||
        topic == "/nlink_linktrack_nodeframe1" ||
        topic == "/nlink_linktrack_nodeframe2" ||
        topic == "/nlink_linktrack_nodeframe3" ||
        topic == "/nlink_linktrack_nodeframe4") {
      continue;
    }
    if (topic == "/nlink_linktrack_nodeframe5") {
      continue;
    }
    subscribeTopic(nh, topic);
    topic_counts_[topic] = 0;
  }
  updateTopicSummary();
  qDebug() << "UwbPanel: subscribed to" << subscribers_.size()
           << "NLinkROS LinkTrack topics";
}

void UwbPanel::subscribeTopic(ros::NodeHandle& nh, const QString& topic) {
  auto callback = [this, topic](const topic_tools::ShapeShifter::ConstPtr& msg) {
    Q_UNUSED(msg);
    QMetaObject::invokeMethod(this, [this, topic]() {
      onUwbMessage(topic);
    }, Qt::QueuedConnection);
  };

  subscribers_.append(
      nh.subscribe<topic_tools::ShapeShifter>(topic.toStdString(), 100, callback));
}

void UwbPanel::onUwbMessage(const QString& topic) {
  updateMessageStats(topic);
  setStatus(SensorStatus::OK);
  setStatusText("Receiving data");
}

void UwbPanel::onTagFrame0(const nlink_parser::LinktrackTagframe0ConstPtr& msg) {
  const QString topic = "/nlink_linktrack_tagframe0";
  updateMessageStats(topic);

  updateTableRow(
      QString("tag:%1").arg(static_cast<int>(msg->id)),
      "Tag",
      QString::number(static_cast<int>(msg->id)),
      vec3Text(msg->pos_3d),
      distanceArrayText(msg->dis_arr),
      QString::number(msg->voltage, 'f', 2),
      QString(),
      "tagframe0");
  setStatus(SensorStatus::OK);
  setStatusText("TagFrame0 live");
}

void UwbPanel::onNodeFrame2(const nlink_parser::LinktrackNodeframe2ConstPtr& msg) {
  const QString topic = "/nlink_linktrack_nodeframe2";
  updateMessageStats(topic);

  updateTableRow(
      QString("node:%1").arg(static_cast<int>(msg->id)),
      "Node",
      QString::number(static_cast<int>(msg->id)),
      vec3Text(msg->pos_3d),
      QString(),
      QString::number(msg->voltage, 'f', 2),
      QString(),
      "nodeframe2");

  QStringList nodes;
  const int count = std::min<int>(msg->nodes.size(), 8);
  for (int i = 0; i < count; ++i) {
    const auto& node = msg->nodes[i];
    if (!hasRangeInfo(node.dis, node.fp_rssi, node.rx_rssi)) continue;
    updateTableRow(
        QString("range:%1:%2").arg(static_cast<int>(msg->id))
                              .arg(static_cast<int>(node.id)),
        "Range",
        QString::number(static_cast<int>(node.id)),
        QString(),
        QString::number(node.dis, 'f', 2),
        QString(),
        QString("FP:%1 RX:%2")
            .arg(node.fp_rssi, 0, 'f', 0)
            .arg(node.rx_rssi, 0, 'f', 0),
        QString("nodeframe2/%1").arg(static_cast<int>(msg->id)));
  }
  setStatus(SensorStatus::OK);
  setStatusText("NodeFrame2 live");
}

void UwbPanel::onNodeFrame1(const nlink_parser::LinktrackNodeframe1ConstPtr& msg) {
  const QString topic = "/nlink_linktrack_nodeframe1";
  updateMessageStats(topic);

  const int count = std::min<int>(msg->nodes.size(), 6);
  for (int i = 0; i < count; ++i) {
    const auto& node = msg->nodes[i];
    updateTableRow(
        QString("node:%1").arg(static_cast<int>(node.id)),
        "Node",
        QString::number(static_cast<int>(node.id)),
        vec3Text(node.pos_3d),
        QString(),
        QString(),
        QString(),
        "nodeframe1");
  }
  setStatus(SensorStatus::OK);
  setStatusText("NodeFrame1 live");
}

void UwbPanel::onNodeFrame3(const nlink_parser::LinktrackNodeframe3ConstPtr& msg) {
  const QString topic = "/nlink_linktrack_nodeframe3";
  updateMessageStats(topic);

  const int count = std::min<int>(msg->nodes.size(), 8);
  for (int i = 0; i < count; ++i) {
    const auto& node = msg->nodes[i];
    if (!hasRangeInfo(node.dis, node.fp_rssi, node.rx_rssi)) continue;
    updateTableRow(
        QString("range:%1:%2").arg(static_cast<int>(msg->id))
                              .arg(static_cast<int>(node.id)),
        "Range",
        QString::number(static_cast<int>(node.id)),
        QString(),
        QString::number(node.dis, 'f', 2),
        QString(),
        QString("FP:%1 RX:%2")
            .arg(node.fp_rssi, 0, 'f', 0)
            .arg(node.rx_rssi, 0, 'f', 0),
        QString("nodeframe3/%1").arg(static_cast<int>(msg->id)));
  }
  setStatus(SensorStatus::OK);
  setStatusText("NodeFrame3 live");
}

void UwbPanel::onNodeFrame4(const nlink_parser::LinktrackNodeframe4ConstPtr& msg) {
  const QString topic = "/nlink_linktrack_nodeframe4";
  updateMessageStats(topic);

  const int tag_count = std::min<int>(msg->tags.size(), 4);
  for (int i = 0; i < tag_count; ++i) {
    const auto& tag = msg->tags[i];
    updateTableRow(
        QString("tag:%1").arg(static_cast<int>(tag.id)),
        "Tag",
        QString::number(static_cast<int>(tag.id)),
        QString(),
        QString(),
        QString::number(tag.voltage, 'f', 2),
        QString(),
        "nodeframe4");

    const int anchor_count = std::min<int>(tag.anchors.size(), 4);
    for (int j = 0; j < anchor_count; ++j) {
      const auto& anchor = tag.anchors[j];
      if (!std::isfinite(anchor.dis) || anchor.dis <= 0.001f) continue;
      updateTableRow(
          QString("tag-range:%1:%2").arg(static_cast<int>(tag.id))
                                    .arg(static_cast<int>(anchor.id)),
          "Tag-Anchor",
          QString::number(static_cast<int>(anchor.id)),
          QString(),
          QString::number(anchor.dis, 'f', 2),
          QString(),
          QString(),
          QString("nodeframe4/tag%1").arg(static_cast<int>(tag.id)));
    }
  }
  setStatus(SensorStatus::OK);
  setStatusText("NodeFrame4 live");
}

void UwbPanel::onNodeFrame5(const nlink_parser::LinktrackNodeframe5ConstPtr& msg) {
  const QString topic = "/nlink_linktrack_nodeframe5";
  updateMessageStats(topic);

  const int count = std::min<int>(msg->nodes.size(), 8);
  for (int i = 0; i < count; ++i) {
    const auto& node = msg->nodes[i];
    if (!hasRangeInfo(node.dis, node.fp_rssi, node.rx_rssi)) continue;
    updateTableRow(
        QString("range:%1:%2").arg(msg->id).arg(node.id),
        "Range",
        QString::number(node.id),
        QString(),
        QString::number(node.dis, 'f', 2),
        QString(),
        QString("FP:%1 RX:%2")
            .arg(node.fp_rssi, 0, 'f', 0)
            .arg(node.rx_rssi, 0, 'f', 0),
        QString("nodeframe5/%1").arg(msg->id));
  }
  setStatus(SensorStatus::OK);
  setStatusText("NodeFrame5 live");
}

void UwbPanel::onAnchorFrame0(const nlink_parser::LinktrackAnchorframe0ConstPtr& msg) {
  const QString topic = "/nlink_linktrack_anchorframe0";
  updateMessageStats(topic);

  const int count = std::min<int>(msg->nodes.size(), 6);
  for (int i = 0; i < count; ++i) {
    const auto& node = msg->nodes[i];
    updateTableRow(
        QString("tag:%1").arg(static_cast<int>(node.id)),
        "Tag",
        QString::number(static_cast<int>(node.id)),
        vec3Text(node.pos_3d),
        distanceArrayText(node.dis_arr),
        QString(),
        QString(),
        "anchorframe0");
  }
  setStatus(SensorStatus::OK);
  setStatusText("AnchorFrame0 live");
}

int UwbPanel::ensureTableRow(const QString& key,
                             const QString& type,
                             const QString& id) {
  auto it = table_rows_.find(key);
  if (it != table_rows_.end()) {
    return it.value();
  }

  const int row = node_table_->rowCount();
  node_table_->insertRow(row);
  table_rows_.insert(key, row);
  node_table_->setItem(row, 0, new QTableWidgetItem(type));
  node_table_->setItem(row, 1, new QTableWidgetItem(id));
  for (int column = 2; column < node_table_->columnCount(); ++column) {
    node_table_->setItem(row, column, new QTableWidgetItem("--"));
  }
  return row;
}

void UwbPanel::updateTableRow(const QString& key,
                              const QString& type,
                              const QString& id,
                              const QString& position,
                              const QString& distance,
                              const QString& voltage,
                              const QString& rssi,
                              const QString& source) {
  const int row = ensureTableRow(key, type, id);
  const QString values[] = {
      position, distance, voltage, rssi, source
  };
  for (int i = 0; i < 5; ++i) {
    if (!values[i].isEmpty()) {
      node_table_->item(row, i + 2)->setText(values[i]);
    }
  }
}

void UwbPanel::updateMessageStats(const QString& topic) {
  notifyTopic(topic);
  ++total_messages_;
  topic_counts_[topic] = topic_counts_.value(topic) + 1;

  const ros::Time now = ros::Time::now();
  if (!last_msg_time_.isZero()) {
    const double dt = (now - last_msg_time_).toSec();
    if (dt > 0.001) {
      frame_rate_val_ = 1.0 / dt;
      frame_rate_->setText(QString("Rate: %1 Hz").arg(frame_rate_val_, 0, 'f', 1));
    }
  }
  last_msg_time_ = now;

  message_count_->setText(QString("Msgs: %1").arg(total_messages_));
  last_topic_->setText("Last topic: " + shortTopicName(topic));
  updateTopicSummary();
}

QString UwbPanel::shortTopicName(const QString& topic) const {
  QString name = topic;
  name.remove("/nlink_linktrack_");
  return name;
}

void UwbPanel::updateTopicSummary() {
  QStringList active;
  for (auto it = topic_counts_.cbegin(); it != topic_counts_.cend(); ++it) {
    if (it.value() > 0) {
      active << QString("%1:%2").arg(shortTopicName(it.key())).arg(it.value());
    }
  }

  if (active.isEmpty()) {
    topic_summary_->setText("Topics: waiting for LinkTrack data");
  } else {
    topic_summary_->setText("Topics: " + active.join("  "));
  }
}

void UwbPanel::onToggleDriver() {
  if (uwb_process_->isRunning()) {
    stopDriver();
  } else {
    startDriver();
  }
}

void UwbPanel::startDriver() {
  QString roslaunch = QStandardPaths::findExecutable("roslaunch");
  if (roslaunch.isEmpty()) {
    roslaunch = "/opt/ros/noetic/bin/roslaunch";
  }

  QStringList args;
  args << "nlink_parser" << "linktrack.launch";
  uwb_process_->start(roslaunch, args);
}

void UwbPanel::stopDriver() {
  uwb_process_->stop();
}

bool UwbPanel::isDriverRunning() const {
  return uwb_process_->isRunning();
}

void UwbPanel::onDriverStarted() {
  btn_start_stop_->setText("Stop UWB");
  btn_start_stop_->setChecked(true);
  setStatusText("Driver running");
}

void UwbPanel::onDriverStopped() {
  btn_start_stop_->setText("Start UWB");
  btn_start_stop_->setChecked(false);
  setStatusText("Driver stopped");
  setStatus(SensorStatus::IDLE);
}

void UwbPanel::onDriverError(const QString& msg) {
  qWarning() << "UWB driver error:" << msg;
  setStatusText("Error: " + msg);
  btn_start_stop_->setText("Start UWB");
  btn_start_stop_->setChecked(false);
  btn_start_stop_->setToolTip("Last error: " + msg);
  setStatus(SensorStatus::ERROR);
}

}  // namespace das_gui

// Copyright (c) 2024 author:pbj
#include "das_gui/RosBagController.h"
#include <ros/master.h>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QDebug>

namespace das_gui {

RosBagController::RosBagController(QObject* parent)
  : QObject(parent)
  , process_(new QProcess(this))
  , stats_timer_(new QTimer(this))
  , msg_info_timer_(new QTimer(this))
  , elapsed_timer_(new QTimer(this))
{
  connect(process_, &QProcess::readyReadStandardOutput,
          this, &RosBagController::onProcessOutput);
  connect(process_, &QProcess::readyReadStandardError,
          this, &RosBagController::onProcessError);
  connect(process_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
          this, &RosBagController::onProcessFinished);
  connect(stats_timer_, &QTimer::timeout, this, &RosBagController::pollStats);
  connect(msg_info_timer_, &QTimer::timeout, this, &RosBagController::queryMsgCount);
  connect(elapsed_timer_, &QTimer::timeout, this, [this]() {
    duration_sec_ += 1.0;
  });
}

RosBagController::~RosBagController() {
  if (recording_) stopRecording();
}

bool RosBagController::startRecording(const std::string& bag_path,
                                       const std::vector<std::string>& topics,
                                       const std::string& compression,
                                       int max_size_mb,
                                       int max_duration_min) {
  if (recording_) {
    emit recordingError("Already recording");
    return false;
  }

  // Ensure output directory exists
  QFileInfo fi(QString::fromStdString(bag_path));
  QDir dir(fi.absolutePath());
  if (!dir.exists()) {
    dir.mkpath(".");
  }

  bag_file_name_ = bag_path;
  compression_ = compression;
  max_file_size_mb_ = max_size_mb;
  max_duration_min_ = max_duration_min;

  // Build rosbag record command
  // Use -O for exact output filename (no extra timestamp suffix)
  QStringList args;
  args << "record" << "-O" << QString::fromStdString(bag_file_name_);

  // Compression
  if (compression == "lz4") {
    args << "--lz4";
  } else if (compression == "bz2") {
    args << "--bz2";
  }

  // Split
  if (max_size_mb > 0) {
    args << "--split" << "--size=" + QString::number(max_size_mb);
  }
  if (max_duration_min > 0) {
    args << "--duration=" + QString::number(max_duration_min) + "m";
  }

  // Add topics
  for (const auto& t : topics) {
    args << QString::fromStdString(t);
  }

  qDebug() << "RosBag: starting rosbag" << args;

  process_->start("rosbag", args);

  if (!process_->waitForStarted(5000)) {
    emit recordingError("Failed to start rosbag process");
    return false;
  }

  recording_ = true;
  file_size_bytes_ = 0;
  duration_sec_ = 0.0;
  msg_count_ = 0;

  stats_timer_->start(1000);  // Poll every 1 second
  msg_info_timer_->start(5000); // Query msg count every 5 seconds
  elapsed_timer_->start(1000); // Increment duration every second

  emit recordingStarted(QString::fromStdString(bag_file_name_));
  return true;
}

void RosBagController::stopRecording() {
  if (!recording_) return;

  stats_timer_->stop();
  msg_info_timer_->stop();
  elapsed_timer_->stop();

  // Send SIGINT to rosbag (graceful stop)
  process_->terminate();
  if (!process_->waitForFinished(10000)) {
    process_->kill();
    process_->waitForFinished(3000);
  }

  // Final stats update — scan for all files one last time
  pollStats();

  recording_ = false;
  emit recordingStopped();
  qDebug() << "RosBag: recording stopped";
}

std::vector<std::string> RosBagController::getAvailableTopics() {
  ros::master::V_TopicInfo topic_info;
  ros::master::getTopics(topic_info);

  std::vector<std::string> topics;
  for (const auto& t : topic_info) {
    topics.push_back(t.name);
  }
  return topics;
}

void RosBagController::onProcessOutput() {
  QString output = QString::fromUtf8(process_->readAllStandardOutput());
  if (!output.trimmed().isEmpty()) {
    qDebug() << "rosbag:" << output.trimmed();
  }
  // Parse message count from rosbag progress output
  // e.g. "Received 12345 messages on ..." or similar
  QRegExp rx("(\\d+)\\s*messages");
  if (rx.indexIn(output) != -1) {
    int64_t count = rx.cap(1).toLongLong();
    if (count > msg_count_) {
      msg_count_ = count;
    }
  }
}

void RosBagController::onProcessError() {
  QString err = QString::fromUtf8(process_->readAllStandardError());
  if (!err.trimmed().isEmpty()) {
    qWarning() << "rosbag stderr:" << err.trimmed();
  }
}

void RosBagController::onProcessFinished(int exitCode, QProcess::ExitStatus status) {
  if (recording_) {
    recording_ = false;
    stats_timer_->stop();
    msg_info_timer_->stop();
    elapsed_timer_->stop();

    // Final stats update
    pollStats();

    if (status == QProcess::CrashExit || exitCode != 0) {
      emit recordingError(QString("rosbag exited abnormally (code %1)").arg(exitCode));
    }
    emit recordingStopped();
  }
}

void RosBagController::pollStats() {
  if (!recording_) return;

  // Scan output directory for all bag files matching our prefix.
  // Handles both plain (-O file.bag → file.bag.active) and
  // --split naming (-O file.bag → file_0.bag.active, file_1.bag, ...).
  QFileInfo fi(QString::fromStdString(bag_file_name_));
  QDir dir = fi.absoluteDir();
  QString base = fi.completeBaseName();  // e.g. "2026-07-01-20-39-13"

  int64_t total_size = 0;

  // Match: base*.bag.active and base*.bag (exclude .active duplicates)
  QStringList name_filters;
  name_filters << base + "*.bag.active" << base + "*.bag";
  QStringList found = dir.entryList(name_filters, QDir::Files, QDir::Name);

  for (const auto& f : found) {
    if (f.endsWith(".active")) {
      total_size += QFileInfo(dir, f).size();
    }
  }

  // If no .active files found (recording may have just finished / rename race),
  // fall back to plain .bag files matching the prefix.
  if (total_size == 0) {
    for (const auto& f : found) {
      if (f.endsWith(".bag") && !f.endsWith(".active")) {
        total_size += QFileInfo(dir, f).size();
      }
    }
  }

  if (total_size > 0) {
    file_size_bytes_ = total_size;
  }

  emit statsUpdated(file_size_bytes_, duration_sec_, msg_count_);
}

void RosBagController::queryMsgCount() {
  if (!recording_) return;

  // Find the current .bag.active file to run "rosbag info" on it
  QFileInfo fi(QString::fromStdString(bag_file_name_));
  QDir dir = fi.absoluteDir();
  QString base = fi.completeBaseName();

  QStringList active_files = dir.entryList(
      QStringList() << base + "*.bag.active", QDir::Files, QDir::Name);
  if (active_files.isEmpty()) return;

  QString target = dir.absoluteFilePath(active_files.first());

  QProcess info_proc;
  info_proc.start("rosbag", QStringList() << "info" << "--yaml" << target);
  if (!info_proc.waitForFinished(2000)) {
    info_proc.kill();
    return;
  }

  QString output = info_proc.readAllStandardOutput();
  // Parse "messages: 1234" line from YAML output
  QRegExp rx("messages:\\s*(\\d+)");
  if (rx.indexIn(output) != -1) {
    msg_count_ = rx.cap(1).toLongLong();
  }
}

}  // namespace das_gui

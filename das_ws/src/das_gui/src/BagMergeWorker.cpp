// Copyright (c) 2024 author:pbj
#include "das_gui/BagMergeWorker.h"

#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <rosbag/query.h>
#include <rosbag/stream.h>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QMap>
#include <QSet>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <vector>

namespace das_gui {
namespace {

struct TopicAccumulator {
  QString datatype;
  QString md5;
  QSet<QString> sources;
};

void validateBagVersion(const rosbag::Bag& bag, const QString& path) {
  if (bag.getMajorVersion() != 2) {
    throw std::runtime_error(
        QString("Unsupported bag version in %1 (expected ROS bag v2)")
            .arg(path).toStdString());
  }
}

rosbag::CompressionType compressionType(const QString& value) {
  if (value == "lz4") return rosbag::compression::LZ4;
  if (value == "bz2") return rosbag::compression::BZ2;
  return rosbag::compression::Uncompressed;
}

}  // namespace

BagMergeWorker::BagMergeWorker(QObject* parent) : QObject(parent) {}

void BagMergeWorker::requestCancel() {
  cancel_requested_.store(true, std::memory_order_relaxed);
}

void BagMergeWorker::scan(const QStringList& input_files) {
  try {
    QMap<QString, TopicAccumulator> accumulated;

    for (const QString& path : input_files) {
      rosbag::Bag bag;
      bag.open(path.toStdString(), rosbag::bagmode::Read);
      validateBagVersion(bag, path);

      rosbag::View view(bag);
      for (const rosbag::ConnectionInfo* connection : view.getConnections()) {
        const QString topic = QString::fromStdString(connection->topic);
        const QString datatype = QString::fromStdString(connection->datatype);
        const QString md5 = QString::fromStdString(connection->md5sum);
        TopicAccumulator& item = accumulated[topic];

        if (!item.datatype.isEmpty() &&
            (item.datatype != datatype || item.md5 != md5)) {
          throw std::runtime_error(
              QString("Topic type conflict for %1: %2 [%3] versus %4 [%5]")
                  .arg(topic, item.datatype, item.md5, datatype, md5)
                  .toStdString());
        }

        item.datatype = datatype;
        item.md5 = md5;
        item.sources.insert(QFileInfo(path).canonicalFilePath());
      }
      bag.close();
    }

    QVector<BagTopicInfo> result;
    result.reserve(accumulated.size());
    for (auto it = accumulated.cbegin(); it != accumulated.cend(); ++it) {
      BagTopicInfo info;
      info.topic = it.key();
      info.datatype = it->datatype;
      info.md5 = it->md5;
      info.source_count = it->sources.size();
      result.push_back(info);
    }
    emit scanFinished(result);
  } catch (const std::exception& e) {
    emit scanFailed(QString::fromLocal8Bit(e.what()));
  }
}

void BagMergeWorker::merge(const BagMergeRequest& request) {
  cancel_requested_.store(false, std::memory_order_relaxed);
  const QString partial_file = request.output_file + ".merge-partial";
  QFile::remove(partial_file);

  try {
    std::vector<std::unique_ptr<rosbag::Bag>> inputs;
    inputs.reserve(static_cast<size_t>(request.input_files.size()));
    rosbag::View merged_view(false);  // Preserve overlapping/duplicate messages.
    QMap<QString, QPair<QString, QString>> selected_types;
    const std::vector<std::string> selected_topics = [&request]() {
      std::vector<std::string> result;
      result.reserve(static_cast<size_t>(request.topics.size()));
      for (const QString& topic : request.topics) result.push_back(topic.toStdString());
      return result;
    }();

    for (const QString& path : request.input_files) {
      auto bag = std::make_unique<rosbag::Bag>();
      bag->open(path.toStdString(), rosbag::bagmode::Read);
      validateBagVersion(*bag, path);

      rosbag::View metadata_view(*bag, rosbag::TopicQuery(selected_topics));
      for (const rosbag::ConnectionInfo* connection : metadata_view.getConnections()) {
        const QString topic = QString::fromStdString(connection->topic);
        const QPair<QString, QString> type(
            QString::fromStdString(connection->datatype),
            QString::fromStdString(connection->md5sum));
        if (selected_types.contains(topic) && selected_types.value(topic) != type) {
          throw std::runtime_error(
              QString("Topic type conflict for %1 while starting merge")
                  .arg(topic).toStdString());
        }
        selected_types.insert(topic, type);
      }
      merged_view.addQuery(*bag, rosbag::TopicQuery(selected_topics));
      inputs.push_back(std::move(bag));
    }

    const quint64 total = merged_view.size();
    rosbag::Bag output;
    output.open(partial_file.toStdString(), rosbag::bagmode::Write);
    output.setCompression(compressionType(request.compression));

    quint64 processed = 0;
    QElapsedTimer progress_timer;
    progress_timer.start();
    for (const rosbag::MessageInstance& message : merged_view) {
      if (cancel_requested_.load(std::memory_order_relaxed)) {
        output.close();
        QFile::remove(partial_file);
        emit mergeCanceled();
        return;
      }

      output.write(message.getTopic(), message.getTime(), message,
                   message.getConnectionHeader());
      ++processed;
      if (processed == total || progress_timer.elapsed() >= 100) {
        emit mergeProgress(processed, total);
        progress_timer.restart();
      }
    }
    output.close();

    // Both paths are in the same directory, so POSIX rename atomically replaces
    // an existing destination without exposing a partially written bag.
    if (std::rename(partial_file.toLocal8Bit().constData(),
                    request.output_file.toLocal8Bit().constData()) != 0) {
      const QString reason = QString::fromLocal8Bit(std::strerror(errno));
      QFile::remove(partial_file);
      throw std::runtime_error(
          QString("Cannot finalize output file: %1").arg(reason).toStdString());
    }

    emit mergeProgress(processed, total);
    emit mergeFinished(request.output_file, processed);
  } catch (const std::exception& e) {
    QFile::remove(partial_file);
    emit mergeFailed(QString::fromLocal8Bit(e.what()));
  }
}

}  // namespace das_gui

// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_BAG_MERGE_WORKER_H
#define DAS_GUI_BAG_MERGE_WORKER_H

#include <QObject>
#include <QString>
#include <QStringList>
#include <QVector>
#include <atomic>

namespace das_gui {

struct BagTopicInfo {
  QString topic;
  QString datatype;
  QString md5;
  int source_count = 0;
};

struct BagMergeRequest {
  QStringList input_files;
  QString output_file;
  QStringList topics;
  QString compression;
};

class BagMergeWorker : public QObject {
  Q_OBJECT

public:
  explicit BagMergeWorker(QObject* parent = nullptr);
  void requestCancel();

public slots:
  void scan(const QStringList& input_files);
  void merge(const BagMergeRequest& request);

signals:
  void scanFinished(const QVector<BagTopicInfo>& topics);
  void scanFailed(const QString& message);
  void mergeProgress(quint64 processed, quint64 total);
  void mergeFinished(const QString& output_file, quint64 messages);
  void mergeCanceled();
  void mergeFailed(const QString& message);

private:
  std::atomic_bool cancel_requested_{false};
};

}  // namespace das_gui

Q_DECLARE_METATYPE(das_gui::BagTopicInfo)
Q_DECLARE_METATYPE(QVector<das_gui::BagTopicInfo>)
Q_DECLARE_METATYPE(das_gui::BagMergeRequest)

#endif  // DAS_GUI_BAG_MERGE_WORKER_H

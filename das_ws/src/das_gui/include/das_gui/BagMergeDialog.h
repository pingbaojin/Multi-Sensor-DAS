// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_BAG_MERGE_DIALOG_H
#define DAS_GUI_BAG_MERGE_DIALOG_H

#include "das_gui/BagMergeWorker.h"
#include <QDialog>
#include <QThread>

class QListWidget;
class QTableWidget;
class QLineEdit;
class QComboBox;
class QProgressBar;
class QLabel;
class QPushButton;

namespace das_gui {

class BagMergeDialog : public QDialog {
  Q_OBJECT

public:
  explicit BagMergeDialog(QWidget* parent = nullptr);
  ~BagMergeDialog() override;

signals:
  void scanRequested(const QStringList& input_files);
  void mergeRequested(const BagMergeRequest& request);

private slots:
  void addInputFiles();
  void removeSelectedFiles();
  void clearInputFiles();
  void browseOutput();
  void selectAllTopics();
  void deselectAllTopics();
  void startMerge();
  void cancelMerge();
  void onScanFinished(const QVector<BagTopicInfo>& topics);
  void onScanFailed(const QString& message);
  void onMergeProgress(quint64 processed, quint64 total);
  void onMergeFinished(const QString& output_file, quint64 messages);
  void onMergeCanceled();
  void onMergeFailed(const QString& message);

private:
  void setupUi();
  void requestTopicScan();
  QStringList inputFiles() const;
  QStringList selectedTopics() const;
  bool validateRequest(BagMergeRequest* request);
  void setBusy(bool busy);

  QListWidget* input_list_;
  QTableWidget* topic_table_;
  QLineEdit* output_edit_;
  QComboBox* compression_combo_;
  QProgressBar* progress_bar_;
  QLabel* status_label_;
  QPushButton* add_button_;
  QPushButton* remove_button_;
  QPushButton* clear_button_;
  QPushButton* browse_button_;
  QPushButton* select_all_button_;
  QPushButton* select_none_button_;
  QPushButton* start_button_;
  QPushButton* cancel_button_;

  QThread worker_thread_;
  BagMergeWorker* worker_;
  QString recent_input_dir_;
  QString recent_output_dir_;
  bool busy_ = false;
  bool scanning_ = false;
  bool scan_valid_ = false;
};

}  // namespace das_gui

#endif  // DAS_GUI_BAG_MERGE_DIALOG_H

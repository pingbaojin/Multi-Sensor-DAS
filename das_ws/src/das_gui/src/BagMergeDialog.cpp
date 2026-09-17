// Copyright (c) 2024 author:pbj
#include "das_gui/BagMergeDialog.h"

#include <QAbstractItemView>
#include <QComboBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

namespace das_gui {

BagMergeDialog::BagMergeDialog(QWidget* parent)
  : QDialog(parent), worker_(new BagMergeWorker()) {
  // MOC records these signal parameter names as written inside namespace
  // das_gui, so register both the short names used by queued connections and
  // the fully-qualified aliases used by external callers.
  qRegisterMetaType<QVector<BagTopicInfo>>("QVector<BagTopicInfo>");
  qRegisterMetaType<QVector<BagTopicInfo>>("QVector<das_gui::BagTopicInfo>");
  qRegisterMetaType<BagMergeRequest>("BagMergeRequest");
  qRegisterMetaType<BagMergeRequest>("das_gui::BagMergeRequest");
  setupUi();

  worker_->moveToThread(&worker_thread_);
  connect(&worker_thread_, &QThread::finished, worker_, &QObject::deleteLater);
  connect(this, &BagMergeDialog::scanRequested,
          worker_, &BagMergeWorker::scan, Qt::QueuedConnection);
  connect(this, &BagMergeDialog::mergeRequested,
          worker_, &BagMergeWorker::merge, Qt::QueuedConnection);
  connect(worker_, &BagMergeWorker::scanFinished,
          this, &BagMergeDialog::onScanFinished);
  connect(worker_, &BagMergeWorker::scanFailed,
          this, &BagMergeDialog::onScanFailed);
  connect(worker_, &BagMergeWorker::mergeProgress,
          this, &BagMergeDialog::onMergeProgress);
  connect(worker_, &BagMergeWorker::mergeFinished,
          this, &BagMergeDialog::onMergeFinished);
  connect(worker_, &BagMergeWorker::mergeCanceled,
          this, &BagMergeDialog::onMergeCanceled);
  connect(worker_, &BagMergeWorker::mergeFailed,
          this, &BagMergeDialog::onMergeFailed);
  worker_thread_.start();
}

BagMergeDialog::~BagMergeDialog() {
  if (busy_) worker_->requestCancel();
  worker_thread_.quit();
  worker_thread_.wait();
}

void BagMergeDialog::setupUi() {
  setWindowTitle("ROS Bag Merge Tool");
  resize(820, 680);
  setMinimumSize(680, 520);

  auto* main_layout = new QVBoxLayout(this);

  auto* input_group = new QGroupBox("Input Bag Files", this);
  auto* input_layout = new QVBoxLayout(input_group);
  input_list_ = new QListWidget(input_group);
  input_list_->setSelectionMode(QAbstractItemView::ExtendedSelection);
  input_layout->addWidget(input_list_);
  auto* input_buttons = new QHBoxLayout();
  add_button_ = new QPushButton("Add...", input_group);
  remove_button_ = new QPushButton("Remove", input_group);
  clear_button_ = new QPushButton("Clear", input_group);
  input_buttons->addWidget(add_button_);
  input_buttons->addWidget(remove_button_);
  input_buttons->addWidget(clear_button_);
  input_buttons->addStretch();
  input_layout->addLayout(input_buttons);
  main_layout->addWidget(input_group, 1);

  auto* topic_group = new QGroupBox("Topics to Keep", this);
  auto* topic_layout = new QVBoxLayout(topic_group);
  topic_table_ = new QTableWidget(0, 3, topic_group);
  topic_table_->setHorizontalHeaderLabels({"Topic", "Type", "Source Bags"});
  topic_table_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  topic_table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  topic_table_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
  topic_table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  topic_table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  topic_table_->setAlternatingRowColors(true);
  topic_layout->addWidget(topic_table_);
  auto* topic_buttons = new QHBoxLayout();
  select_all_button_ = new QPushButton("Select All", topic_group);
  select_none_button_ = new QPushButton("Deselect All", topic_group);
  topic_buttons->addWidget(select_all_button_);
  topic_buttons->addWidget(select_none_button_);
  topic_buttons->addStretch();
  topic_layout->addLayout(topic_buttons);
  main_layout->addWidget(topic_group, 2);

  auto* output_group = new QGroupBox("Output", this);
  auto* output_layout = new QFormLayout(output_group);
  auto* path_layout = new QHBoxLayout();
  output_edit_ = new QLineEdit(output_group);
  output_edit_->setPlaceholderText("Choose the merged .bag output file");
  browse_button_ = new QPushButton("...", output_group);
  browse_button_->setFixedWidth(40);
  path_layout->addWidget(output_edit_);
  path_layout->addWidget(browse_button_);
  output_layout->addRow("File:", path_layout);
  compression_combo_ = new QComboBox(output_group);
  compression_combo_->addItem("None", "none");
  compression_combo_->addItem("LZ4 (fast)", "lz4");
  compression_combo_->addItem("BZ2 (compact)", "bz2");
  compression_combo_->setCurrentIndex(1);
  output_layout->addRow("Compression:", compression_combo_);
  main_layout->addWidget(output_group);

  progress_bar_ = new QProgressBar(this);
  progress_bar_->setRange(0, 100);
  progress_bar_->setValue(0);
  status_label_ = new QLabel("Add at least two ROS1 bag files.", this);
  main_layout->addWidget(progress_bar_);
  main_layout->addWidget(status_label_);

  auto* action_layout = new QHBoxLayout();
  action_layout->addStretch();
  cancel_button_ = new QPushButton("Cancel Merge", this);
  cancel_button_->setEnabled(false);
  start_button_ = new QPushButton("Start Merge", this);
  start_button_->setDefault(true);
  action_layout->addWidget(cancel_button_);
  action_layout->addWidget(start_button_);
  main_layout->addLayout(action_layout);

  connect(add_button_, &QPushButton::clicked, this, &BagMergeDialog::addInputFiles);
  connect(remove_button_, &QPushButton::clicked, this, &BagMergeDialog::removeSelectedFiles);
  connect(clear_button_, &QPushButton::clicked, this, &BagMergeDialog::clearInputFiles);
  connect(browse_button_, &QPushButton::clicked, this, &BagMergeDialog::browseOutput);
  connect(select_all_button_, &QPushButton::clicked, this, &BagMergeDialog::selectAllTopics);
  connect(select_none_button_, &QPushButton::clicked, this, &BagMergeDialog::deselectAllTopics);
  connect(start_button_, &QPushButton::clicked, this, &BagMergeDialog::startMerge);
  connect(cancel_button_, &QPushButton::clicked, this, &BagMergeDialog::cancelMerge);
}

void BagMergeDialog::addInputFiles() {
  const QString start_dir = recent_input_dir_.isEmpty()
      ? QDir::homePath() : recent_input_dir_;
  const QStringList files = QFileDialog::getOpenFileNames(
      this, "Select ROS Bag Files", start_dir, "ROS Bag Files (*.bag);;All Files (*)");
  if (files.isEmpty()) return;

  QSet<QString> existing;
  for (int i = 0; i < input_list_->count(); ++i) {
    existing.insert(QFileInfo(input_list_->item(i)->text()).canonicalFilePath());
  }
  for (const QString& file : files) {
    const QString canonical = QFileInfo(file).canonicalFilePath();
    if (!canonical.isEmpty() && !existing.contains(canonical)) {
      input_list_->addItem(canonical);
      existing.insert(canonical);
    }
  }
  recent_input_dir_ = QFileInfo(files.first()).absolutePath();
  if (output_edit_->text().trimmed().isEmpty()) {
    output_edit_->setText(QDir(recent_input_dir_).filePath("merged.bag"));
    recent_output_dir_ = recent_input_dir_;
  }
  requestTopicScan();
}

void BagMergeDialog::removeSelectedFiles() {
  qDeleteAll(input_list_->selectedItems());
  requestTopicScan();
}

void BagMergeDialog::clearInputFiles() {
  input_list_->clear();
  requestTopicScan();
}

void BagMergeDialog::browseOutput() {
  const QString start = output_edit_->text().trimmed().isEmpty()
      ? QDir(recent_output_dir_.isEmpty() ? QDir::homePath() : recent_output_dir_)
            .filePath("merged.bag")
      : output_edit_->text().trimmed();
  QString file = QFileDialog::getSaveFileName(
      this, "Save Merged Bag", start, "ROS Bag Files (*.bag)");
  if (file.isEmpty()) return;
  if (!file.endsWith(".bag", Qt::CaseInsensitive)) file += ".bag";
  output_edit_->setText(QDir::cleanPath(file));
  recent_output_dir_ = QFileInfo(file).absolutePath();
}

void BagMergeDialog::selectAllTopics() {
  for (int row = 0; row < topic_table_->rowCount(); ++row)
    topic_table_->item(row, 0)->setCheckState(Qt::Checked);
}

void BagMergeDialog::deselectAllTopics() {
  for (int row = 0; row < topic_table_->rowCount(); ++row)
    topic_table_->item(row, 0)->setCheckState(Qt::Unchecked);
}

QStringList BagMergeDialog::inputFiles() const {
  QStringList files;
  for (int i = 0; i < input_list_->count(); ++i)
    files.push_back(input_list_->item(i)->text());
  return files;
}

QStringList BagMergeDialog::selectedTopics() const {
  QStringList topics;
  for (int row = 0; row < topic_table_->rowCount(); ++row) {
    if (topic_table_->item(row, 0)->checkState() == Qt::Checked)
      topics.push_back(topic_table_->item(row, 0)->text());
  }
  return topics;
}

void BagMergeDialog::requestTopicScan() {
  scan_valid_ = false;
  topic_table_->setRowCount(0);
  const QStringList files = inputFiles();
  if (files.isEmpty()) {
    scanning_ = false;
    status_label_->setText("Add at least two ROS1 bag files.");
    return;
  }
  scanning_ = true;
  add_button_->setEnabled(false);
  remove_button_->setEnabled(false);
  clear_button_->setEnabled(false);
  start_button_->setEnabled(false);
  status_label_->setText("Scanning bag metadata...");
  emit scanRequested(files);
}

bool BagMergeDialog::validateRequest(BagMergeRequest* request) {
  request->input_files = inputFiles();
  if (request->input_files.size() < 2) {
    QMessageBox::warning(this, "Cannot Merge", "Select at least two bag files.");
    return false;
  }
  if (!scan_valid_) {
    QMessageBox::warning(this, "Cannot Merge", "Wait for bag metadata scanning to finish.");
    return false;
  }

  request->topics = selectedTopics();
  if (request->topics.isEmpty()) {
    QMessageBox::warning(this, "Cannot Merge", "Select at least one topic to keep.");
    return false;
  }

  QString output = output_edit_->text().trimmed();
  if (output.isEmpty()) {
    QMessageBox::warning(this, "Cannot Merge", "Choose an output bag file.");
    return false;
  }
  if (!output.endsWith(".bag", Qt::CaseInsensitive)) output += ".bag";
  request->output_file = QDir::cleanPath(QFileInfo(output).absoluteFilePath());
  output_edit_->setText(request->output_file);
  request->compression = compression_combo_->currentData().toString();

  QFileInfo output_info(request->output_file);
  if (!output_info.absoluteDir().exists() ||
      !QFileInfo(output_info.absolutePath()).isWritable()) {
    QMessageBox::warning(this, "Cannot Merge", "The output directory is not writable.");
    return false;
  }

  for (const QString& input : request->input_files) {
    if (QFileInfo(input).canonicalFilePath() == request->output_file) {
      QMessageBox::warning(this, "Cannot Merge",
                           "The output file cannot be one of the input files.");
      return false;
    }
  }

  if (output_info.exists() &&
      QMessageBox::question(this, "Replace Output",
                            "The output file already exists. Replace it after a successful merge?",
                            QMessageBox::Yes | QMessageBox::No,
                            QMessageBox::No) != QMessageBox::Yes) {
    return false;
  }
  return true;
}

void BagMergeDialog::startMerge() {
  BagMergeRequest request;
  if (!validateRequest(&request)) return;
  progress_bar_->setRange(0, 100);
  progress_bar_->setValue(0);
  status_label_->setText("Preparing merge...");
  setBusy(true);
  emit mergeRequested(request);
}

void BagMergeDialog::cancelMerge() {
  if (!busy_) return;
  cancel_button_->setEnabled(false);
  status_label_->setText("Canceling after the current message...");
  worker_->requestCancel();
}

void BagMergeDialog::onScanFinished(const QVector<BagTopicInfo>& topics) {
  scanning_ = false;
  add_button_->setEnabled(true);
  remove_button_->setEnabled(true);
  clear_button_->setEnabled(true);
  start_button_->setEnabled(true);
  topic_table_->setRowCount(topics.size());
  for (int row = 0; row < topics.size(); ++row) {
    auto* topic_item = new QTableWidgetItem(topics[row].topic);
    topic_item->setFlags(topic_item->flags() | Qt::ItemIsUserCheckable);
    topic_item->setCheckState(Qt::Checked);
    topic_item->setToolTip(QString("MD5: %1").arg(topics[row].md5));
    topic_table_->setItem(row, 0, topic_item);
    topic_table_->setItem(row, 1, new QTableWidgetItem(topics[row].datatype));
    topic_table_->setItem(row, 2,
                          new QTableWidgetItem(QString::number(topics[row].source_count)));
  }
  scan_valid_ = true;
  status_label_->setText(QString("Found %1 topics in %2 bag files.")
                             .arg(topics.size()).arg(input_list_->count()));
}

void BagMergeDialog::onScanFailed(const QString& message) {
  scanning_ = false;
  add_button_->setEnabled(true);
  remove_button_->setEnabled(true);
  clear_button_->setEnabled(true);
  start_button_->setEnabled(true);
  scan_valid_ = false;
  topic_table_->setRowCount(0);
  status_label_->setText("Bag scan failed.");
  QMessageBox::critical(this, "Bag Scan Error", message);
}

void BagMergeDialog::onMergeProgress(quint64 processed, quint64 total) {
  if (total == 0) {
    progress_bar_->setValue(100);
  } else {
    progress_bar_->setValue(static_cast<int>((processed * 100) / total));
  }
  status_label_->setText(QString("Merging: %1 / %2 messages")
                             .arg(processed).arg(total));
}

void BagMergeDialog::onMergeFinished(const QString& output_file, quint64 messages) {
  setBusy(false);
  progress_bar_->setValue(100);
  status_label_->setText(QString("Completed: %1 messages").arg(messages));
  QMessageBox::information(this, "Merge Complete",
                           QString("Merged %1 messages into:\n%2")
                               .arg(messages).arg(output_file));
}

void BagMergeDialog::onMergeCanceled() {
  setBusy(false);
  progress_bar_->setValue(0);
  status_label_->setText("Merge canceled; partial output was removed.");
}

void BagMergeDialog::onMergeFailed(const QString& message) {
  setBusy(false);
  status_label_->setText("Merge failed; partial output was removed.");
  QMessageBox::critical(this, "Merge Error", message);
}

void BagMergeDialog::setBusy(bool busy) {
  busy_ = busy;
  input_list_->setEnabled(!busy);
  topic_table_->setEnabled(!busy);
  add_button_->setEnabled(!busy);
  remove_button_->setEnabled(!busy);
  clear_button_->setEnabled(!busy);
  browse_button_->setEnabled(!busy);
  select_all_button_->setEnabled(!busy);
  select_none_button_->setEnabled(!busy);
  output_edit_->setEnabled(!busy);
  compression_combo_->setEnabled(!busy);
  start_button_->setEnabled(!busy && !scanning_);
  cancel_button_->setEnabled(busy);
}

}  // namespace das_gui

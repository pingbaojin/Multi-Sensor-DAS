// Copyright (c) 2024 author:pbj
#include "das_gui/RecordDialog.h"
#include "das_gui/ConfigManager.h"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QGridLayout>
#include <QFileDialog>
#include <QMessageBox>
#include <QHeaderView>
#include <QDateTime>
#include <QDebug>
#include <QMap>
#include <QSet>
#include <ros/master.h>

namespace das_gui {

RecordDialog::RecordDialog(QWidget* parent)
  : QDialog(parent)
{
  setupUi();
  refreshTopics();
}

void RecordDialog::setupUi() {
  setWindowTitle("Record ROS Bag");
  resize(600, 550);
  setMinimumSize(500, 400);

  auto* main_layout = new QVBoxLayout(this);

  // ============================================================
  // Section 1: Save Location
  // ============================================================
  auto* grp_save = new QGroupBox("Save Location", this);
  auto* save_layout = new QGridLayout(grp_save);

  // Directory row
  save_layout->addWidget(new QLabel("Directory:", this), 0, 0);
  edit_dir_ = new QLineEdit("/docker_ws/data", this);
  save_layout->addWidget(edit_dir_, 0, 1);
  btn_browse_ = new QPushButton("...", this);
  btn_browse_->setFixedWidth(36);
  btn_browse_->setToolTip("Browse for output directory");
  connect(btn_browse_, &QPushButton::clicked, this, &RecordDialog::onBrowse);
  save_layout->addWidget(btn_browse_, 0, 2);

  // Filename row
  save_layout->addWidget(new QLabel("Filename:", this), 1, 0);
  edit_filename_ = new QLineEdit(this);
  edit_filename_->setPlaceholderText(defaultFilename());
  connect(edit_filename_, &QLineEdit::textEdited, this, &RecordDialog::onFilenameEdited);
  save_layout->addWidget(edit_filename_, 1, 1, 1, 2);

  // Preview label
  label_preview_ = new QLabel(this);
  label_preview_->setStyleSheet("color: #888; font-size: 11px;");
  updatePreview();
  save_layout->addWidget(label_preview_, 2, 1, 1, 2);

  main_layout->addWidget(grp_save);

  // ============================================================
  // Section 2: Topic Selection
  // ============================================================
  auto* grp_topics = new QGroupBox("Topics", this);
  auto* topic_layout = new QVBoxLayout(grp_topics);

  topic_tree_ = new QTreeWidget(this);
  topic_tree_->setHeaderLabels({"Topic", "Type"});
  topic_tree_->header()->setStretchLastSection(true);
  topic_tree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  topic_tree_->setRootIsDecorated(false);
  topic_tree_->setSelectionMode(QAbstractItemView::NoSelection);
  topic_layout->addWidget(topic_tree_, 1);

  // Topic control row
  auto* topic_ctrl = new QHBoxLayout();
  btn_all_ = new QPushButton("Select All", this);
  connect(btn_all_, &QPushButton::clicked, this, &RecordDialog::onSelectAll);
  topic_ctrl->addWidget(btn_all_);

  btn_none_ = new QPushButton("Deselect All", this);
  connect(btn_none_, &QPushButton::clicked, this, &RecordDialog::onDeselectAll);
  topic_ctrl->addWidget(btn_none_);

  topic_ctrl->addStretch();

  label_topic_count_ = new QLabel(this);
  topic_ctrl->addWidget(label_topic_count_);

  topic_layout->addLayout(topic_ctrl);
  main_layout->addWidget(grp_topics, 1);

  // ============================================================
  // Section 3: Options
  // ============================================================
  auto* grp_opts = new QGroupBox("Options", this);
  auto* opts_layout = new QFormLayout(grp_opts);

  // Compression
  combo_compression_ = new QComboBox(this);
  combo_compression_->addItem("None", "none");
  combo_compression_->addItem("LZ4 (fast)", "lz4");
  combo_compression_->addItem("BZ2 (compact)", "bz2");
  combo_compression_->setCurrentIndex(1);  // Default LZ4
  opts_layout->addRow("Compression:", combo_compression_);

  // Max file size
  spin_max_size_ = new QSpinBox(this);
  spin_max_size_->setRange(0, 100000);
  spin_max_size_->setValue(2000);
  spin_max_size_->setSuffix(" MB");
  spin_max_size_->setSpecialValueText("No split");
  spin_max_size_->setToolTip("0 = no split by size");
  opts_layout->addRow("Max Size:", spin_max_size_);

  // Max duration
  spin_max_duration_ = new QSpinBox(this);
  spin_max_duration_->setRange(0, 1440);
  spin_max_duration_->setValue(30);
  spin_max_duration_->setSuffix(" min");
  spin_max_duration_->setSpecialValueText("No limit");
  spin_max_duration_->setToolTip("0 = no limit");
  opts_layout->addRow("Max Duration:", spin_max_duration_);

  main_layout->addWidget(grp_opts);

  // ============================================================
  // Bottom Buttons
  // ============================================================
  auto* btn_layout = new QHBoxLayout();
  btn_layout->addStretch();

  btn_cancel_ = new QPushButton("Cancel", this);
  connect(btn_cancel_, &QPushButton::clicked, this, &QDialog::reject);
  btn_layout->addWidget(btn_cancel_);

  btn_start_ = new QPushButton("Start Recording", this);
  btn_start_->setStyleSheet(
      "QPushButton { background-color: #c0392b; color: white; font-weight: bold; "
      "padding: 6px 20px; } "
      "QPushButton:hover { background-color: #e74c3c; }");
  connect(btn_start_, &QPushButton::clicked, this, &RecordDialog::onStartClicked);
  btn_layout->addWidget(btn_start_);

  main_layout->addLayout(btn_layout);
}

QString RecordDialog::defaultFilename() const {
  // ROS standard: nsec-precision timestamp
  return QDateTime::currentDateTime().toString("yyyy-MM-dd-HH-mm-ss") + ".bag";
}

void RecordDialog::setOutputDirectory(const QString& dir) {
  if (!dir.isEmpty()) {
    edit_dir_->setText(dir);
  }
}

void RecordDialog::setCompression(const QString& comp) {
  int idx = combo_compression_->findData(comp);
  if (idx >= 0) {
    combo_compression_->setCurrentIndex(idx);
  }
}

void RecordDialog::setMaxFileSizeMB(int mb) {
  spin_max_size_->setValue(mb);
}

void RecordDialog::setMaxDurationMin(int minutes) {
  spin_max_duration_->setValue(minutes);
}

void RecordDialog::refreshTopics() {
  topic_tree_->clear();

  ros::master::V_TopicInfo topic_info;
  QMap<QString, QString> active_topics;
  if (!ros::master::getTopics(topic_info)) {
    label_topic_count_->setText("Using configured topics; ROS master fetch failed");
  } else {
    for (const auto& t : topic_info) {
      active_topics[QString::fromStdString(t.name)] =
          QString::fromStdString(t.datatype);
    }
  }

  QSet<QString> added;
  auto addTopic = [this, &added, &active_topics](const QString& name) {
    if (name.isEmpty() || added.contains(name)) return;

    auto* item = new QTreeWidgetItem(topic_tree_);
    item->setText(0, name);
    item->setText(1, active_topics.value(name, "configured"));
    item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
    item->setCheckState(0, Qt::Checked);  // Default: record all
    if (!active_topics.contains(name)) {
      item->setToolTip(0, "Configured topic; not currently advertised by ROS master");
      item->setToolTip(1, "Topic type will be resolved by rosbag when data is published");
    }
    added.insert(name);
  };

  const auto& rec_cfg = ConfigManager::instance().recordingConfig();
  for (const auto& topic : rec_cfg.topics) {
    addTopic(QString::fromStdString(topic));
  }
  for (auto it = active_topics.cbegin(); it != active_topics.cend(); ++it) {
    addTopic(it.key());
  }

  label_topic_count_->setText(
      QString("%1 topics").arg(topic_tree_->topLevelItemCount()));
}

std::vector<std::string> RecordDialog::selectedTopics() const {
  std::vector<std::string> topics;
  for (int i = 0; i < topic_tree_->topLevelItemCount(); ++i) {
    auto* item = topic_tree_->topLevelItem(i);
    if (item->checkState(0) == Qt::Checked) {
      topics.push_back(item->text(0).toStdString());
    }
  }
  return topics;
}

QString RecordDialog::outputDirectory() const {
  return edit_dir_->text();
}

QString RecordDialog::bagFilename() const {
  QString name = edit_filename_->text().trimmed();
  if (name.isEmpty()) {
    name = defaultFilename();
  }
  return name;
}

std::string RecordDialog::compression() const {
  return combo_compression_->currentData().toString().toStdString();
}

int RecordDialog::maxFileSizeMB() const {
  return spin_max_size_->value();
}

int RecordDialog::maxDurationMin() const {
  return spin_max_duration_->value();
}

// --- Private Slots ---

void RecordDialog::onBrowse() {
  QString dir = QFileDialog::getExistingDirectory(
      this, "Select Output Directory", edit_dir_->text());
  if (!dir.isEmpty()) {
    edit_dir_->setText(dir);
  }
}

void RecordDialog::onSelectAll() {
  for (int i = 0; i < topic_tree_->topLevelItemCount(); ++i) {
    topic_tree_->topLevelItem(i)->setCheckState(0, Qt::Checked);
  }
}

void RecordDialog::onDeselectAll() {
  for (int i = 0; i < topic_tree_->topLevelItemCount(); ++i) {
    topic_tree_->topLevelItem(i)->setCheckState(0, Qt::Unchecked);
  }
}

void RecordDialog::onFilenameEdited() {
  user_edited_name_ = true;
  updatePreview();
}

void RecordDialog::updatePreview() {
  QString name = edit_filename_->text().trimmed();
  if (name.isEmpty()) {
    name = defaultFilename();
    label_preview_->setText(
        QString("Full path: %1/%2").arg(edit_dir_->text(), name));
  } else {
    if (!name.endsWith(".bag")) {
      name += ".bag";
    }
    label_preview_->setText(
        QString("Full path: %1/%2").arg(edit_dir_->text(), name));
  }
}

void RecordDialog::onStartClicked() {
  QString dir = edit_dir_->text().trimmed();
  if (dir.isEmpty()) {
    QMessageBox::warning(this, "Error", "Please specify an output directory.");
    return;
  }

  auto topics = selectedTopics();
  if (topics.empty()) {
    QMessageBox::warning(this, "Error",
        "No topics selected. Please select at least one topic or use Select All.");
    return;
  }

  accept();  // Close dialog with QDialog::Accepted
}

}  // namespace das_gui

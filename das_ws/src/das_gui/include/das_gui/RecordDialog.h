// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_RECORD_DIALOG_H
#define DAS_GUI_RECORD_DIALOG_H

#include <QDialog>
#include <QLineEdit>
#include <QPushButton>
#include <QCheckBox>
#include <QComboBox>
#include <QSpinBox>
#include <QTreeWidget>
#include <QLabel>
#include <QGroupBox>
#include <string>
#include <vector>

namespace das_gui {

/**
 * @brief Dialog for configuring and starting a rosbag recording.
 *
 * Allows the user to:
 *   - Choose an output directory and filename (default: ROS timestamp format)
 *   - Select which topics to record (with Select All / Deselect All)
 *   - Set compression and split options
 */
class RecordDialog : public QDialog {
  Q_OBJECT

public:
  explicit RecordDialog(QWidget* parent = nullptr);

  /** @brief Populate the topic list from the ROS master. */
  void refreshTopics();

  /** @brief Pre-set the output directory. */
  void setOutputDirectory(const QString& dir);

  /** @brief Pre-set the compression. */
  void setCompression(const QString& comp);

  /** @brief Pre-set max file size in MB. */
  void setMaxFileSizeMB(int mb);

  /** @brief Pre-set max duration in minutes. */
  void setMaxDurationMin(int minutes);

  /** @brief The selected output directory. */
  QString outputDirectory() const;

  /** @brief The user-specified filename prefix (without .bag extension). */
  QString bagFilename() const;

  /** @brief List of checked topic names. */
  std::vector<std::string> selectedTopics() const;

  /** @brief Compression type ("none", "lz4", "bz2"). */
  std::string compression() const;

  /** @brief Max file size in MB (0 = no split). */
  int maxFileSizeMB() const;

  /** @brief Max duration in minutes (0 = no limit). */
  int maxDurationMin() const;

private slots:
  void onBrowse();
  void onSelectAll();
  void onDeselectAll();
  void onFilenameEdited();
  void onStartClicked();

private:
  void setupUi();
  void updatePreview();
  QString defaultFilename() const;

  // --- Top: save location ---
  QLineEdit* edit_dir_;
  QPushButton* btn_browse_;
  QLineEdit* edit_filename_;
  QLabel* label_preview_;

  // --- Middle: topic list ---
  QTreeWidget* topic_tree_;
  QPushButton* btn_all_;
  QPushButton* btn_none_;
  QLabel* label_topic_count_;

  // --- Bottom: options ---
  QComboBox* combo_compression_;
  QSpinBox* spin_max_size_;
  QSpinBox* spin_max_duration_;

  // --- Buttons ---
  QPushButton* btn_start_;
  QPushButton* btn_cancel_;

  bool user_edited_name_ = false;
};

}  // namespace das_gui

#endif  // DAS_GUI_RECORD_DIALOG_H

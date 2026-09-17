// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_ROS_BAG_CONTROLLER_H
#define DAS_GUI_ROS_BAG_CONTROLLER_H

#include <QObject>
#include <QProcess>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <string>
#include <vector>

namespace das_gui {

/**
 * @brief Controller for rosbag recording via child process.
 *
 * Spawns "rosbag record" as a QProcess for reliable recording.
 * Supports LZ4 compression, auto-split by size or duration.
 */
class RosBagController : public QObject {
  Q_OBJECT

public:
  explicit RosBagController(QObject* parent = nullptr);
  ~RosBagController();

  /** @brief Start recording.
   *  @param bag_path  Full path to the output bag file (dir + filename).
   *  @param topics    List of topic names to record.
   *  @param compression  "none", "lz4", or "bz2".
   *  @param max_size_mb  0 = no split by size.
   *  @param max_duration_min  0 = no split by duration.
   */
  bool startRecording(const std::string& bag_path,
                      const std::vector<std::string>& topics,
                      const std::string& compression = "lz4",
                      int max_size_mb = 0,
                      int max_duration_min = 0);

  /** @brief Stop recording (sends SIGINT to rosbag process). */
  void stopRecording();

  /** @brief Whether recording is active. */
  bool isRecording() const { return recording_; }

  /** @brief Path to the current bag file. */
  std::string currentBagPath() const { return bag_file_name_; }

  /** @brief Get list of all available ROS topics. */
  static std::vector<std::string> getAvailableTopics();

  /** @brief Set max file size (MB). */
  void setMaxFileSize(int mb) { max_file_size_mb_ = mb; }

  /** @brief Set max duration (minutes). */
  void setMaxDuration(int minutes) { max_duration_min_ = minutes; }

signals:
  void recordingStarted(const QString& bagPath);
  void recordingStopped();
  void recordingError(const QString& message);
  void statsUpdated(int64_t fileSizeBytes, double durationSec, int64_t msgCount);

private slots:
  void onProcessOutput();
  void onProcessError();
  void onProcessFinished(int exitCode, QProcess::ExitStatus status);
  void pollStats();
  void queryMsgCount();

private:
  QProcess* process_;
  QTimer* stats_timer_;
  QTimer* msg_info_timer_;  // Periodic rosbag info query for message count

  bool recording_ = false;
  std::string output_dir_;
  std::string bag_file_name_;
  std::string compression_;
  int max_file_size_mb_ = 2000;
  int max_duration_min_ = 30;

  // Stats
  int64_t file_size_bytes_ = 0;
  double duration_sec_ = 0;
  int64_t msg_count_ = 0;
  QTimer* elapsed_timer_;
};

}  // namespace das_gui

#endif  // DAS_GUI_ROS_BAG_CONTROLLER_H

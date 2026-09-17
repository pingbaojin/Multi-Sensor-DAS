// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_SENSOR_PROCESS_MANAGER_H
#define DAS_GUI_SENSOR_PROCESS_MANAGER_H

#include <QObject>
#include <QProcess>
#include <QProcessEnvironment>
#include <QString>

namespace das_gui {

/**
 * @brief Manages the lifecycle of a single sensor driver process.
 *
 * Wraps QProcess to provide start/stop control with graceful
 * shutdown (SIGINT → wait → SIGKILL) and state signals.
 * Follows the same pattern established by RosBagController.
 */
class SensorProcessManager : public QObject {
  Q_OBJECT

public:
  explicit SensorProcessManager(const QString& display_name,
                                 QObject* parent = nullptr);
  ~SensorProcessManager();

  /** @brief Launch a driver process. Returns true on success. */
  bool start(const QString& program, const QStringList& args);

  /** @brief Gracefully stop the driver process. */
  void stop();

  /** @brief Whether the process is currently running. */
  bool isRunning() const;

  /** @brief Human-readable name for this sensor driver. */
  QString displayName() const { return display_name_; }

  /** @brief Access the underlying QProcess (for output parsing, etc.). */
  QProcess* process() const { return process_; }

signals:
  void started();
  void stopped();
  void errorOccurred(const QString& message);

private slots:
  void onProcessFinished(int exitCode, QProcess::ExitStatus status);
  void onProcessError(QProcess::ProcessError error);
  void onReadyReadStderr();

private:
  QProcess* process_;
  QString display_name_;
  bool stopping_ = false;  // true during intentional stop → suppress error
};

}  // namespace das_gui

#endif  // DAS_GUI_SENSOR_PROCESS_MANAGER_H

// Copyright (c) 2024 author:pbj
#include "das_gui/SensorProcessManager.h"
#include <QDebug>
#include <QDir>
#include <QFileInfo>
#include <ros/package.h>
#include <stdexcept>

namespace das_gui {

// Helper: derive project root from das_gui package path and return
// an environment enriched with all sibling workspace paths.
// Sets ROS_PACKAGE_PATH (src dirs for finding packages/launch files),
// CMAKE_PREFIX_PATH (devel dirs for finding executables), and PATH.
static QProcessEnvironment enrichedEnvironment()
{
  auto env = QProcessEnvironment::systemEnvironment();

  try {
    std::string das_pkg = ros::package::getPath("das_gui");
    // das_pkg = ".../Multi-Sensor-DAS/das_ws/src/das_gui"
    QDir project_root(QString::fromStdString(das_pkg));
    project_root.cdUp();  // -> das_ws/src
    project_root.cdUp();  // -> das_ws
    project_root.cdUp();  // -> Multi-Sensor-DAS
    QString root = project_root.absolutePath();

    // Workspace names (must match filesystem)
    static const char* workspaces[] = {
      "IMU_ws", "Gemini335L", "leishen_ws", "NLinkROS", "das_ws"
    };

    // --- 1. Enrich ROS_PACKAGE_PATH with src dirs ---
    {
      QString current = env.value("ROS_PACKAGE_PATH");
      QStringList parts = current.split(':', QString::SkipEmptyParts);
      for (const char* ws : workspaces) {
        QDir src_dir(root + "/" + ws + "/src");
        if (src_dir.exists()) {
          QString path = src_dir.absolutePath();
          if (!parts.contains(path)) parts.prepend(path);
        }
      }
      env.insert("ROS_PACKAGE_PATH", parts.join(':'));
    }

    // --- 2. Enrich CMAKE_PREFIX_PATH with devel dirs ---
    // catkin_find uses this to locate executables in <prefix>/lib/<pkg>/
    {
      QString current = env.value("CMAKE_PREFIX_PATH");
      QStringList parts = current.split(':', QString::SkipEmptyParts);
      for (const char* ws : workspaces) {
        QDir devel_dir(root + "/" + ws + "/devel");
        if (devel_dir.exists()) {
          QString path = devel_dir.absolutePath();
          if (!parts.contains(path)) parts.prepend(path);
        }
      }
      env.insert("CMAKE_PREFIX_PATH", parts.join(':'));
    }

    // --- 3. Enrich PATH with devel lib dirs (belt-and-suspenders) ---
    {
      QString current = env.value("PATH");
      QStringList parts = current.split(':', QString::SkipEmptyParts);
      for (const char* ws : workspaces) {
        QDir lib_dir(root + "/" + ws + "/devel/lib");
        if (lib_dir.exists()) {
          // Add both devel/lib and each devel/lib/<pkg> subdirectory
          QString lib_path = lib_dir.absolutePath();
          if (!parts.contains(lib_path)) parts.prepend(lib_path);
          // Add individual package lib dirs
          for (const QFileInfo& entry : lib_dir.entryInfoList(QDir::Dirs | QDir::NoDotAndDotDot)) {
            QString pkg_lib = entry.absoluteFilePath();
            if (!parts.contains(pkg_lib)) parts.prepend(pkg_lib);
          }
        }
      }
      env.insert("PATH", parts.join(':'));
    }

    qDebug() << "SensorProcessManager: enriched environment with workspace paths";
  } catch (const std::exception& e) {
    qWarning() << "SensorProcessManager: cannot enrich environment:" << e.what();
  }

  return env;
}

static bool routeDeleteFailureCanBeIgnored(const QByteArray& error)
{
  const QString text = QString::fromLocal8Bit(error).toLower();
  return text.contains("no such process")
         || text.contains("cannot find")
         || text.contains("not in table");
}

static bool runRouteDelete(const QString& program,
                           const QStringList& args,
                           QByteArray* stderr_output)
{
  QProcess route_process;
  route_process.setProcessChannelMode(QProcess::SeparateChannels);
  route_process.start(program, args);
  if (!route_process.waitForStarted(1000)) {
    if (stderr_output) {
      *stderr_output = route_process.errorString().toLocal8Bit();
    }
    return false;
  }
  route_process.waitForFinished(2000);
  if (stderr_output) {
    *stderr_output = route_process.readAllStandardError();
  }
  return route_process.exitStatus() == QProcess::NormalExit
         && route_process.exitCode() == 0;
}

static void clearConflictingLidarRoute()
{
  const QStringList ip_args = {
    "route", "del", "192.168.1.0/24", "dev", "enp4s0"
  };

  QByteArray ip_error;
  if (runRouteDelete("/usr/sbin/ip", ip_args, &ip_error)
      || routeDeleteFailureCanBeIgnored(ip_error)) {
    return;
  }

  QByteArray sudo_error;
  QStringList sudo_args;
  sudo_args << "-n" << "/usr/sbin/ip";
  sudo_args << ip_args;
  if (runRouteDelete("/usr/bin/sudo", sudo_args, &sudo_error)
      || routeDeleteFailureCanBeIgnored(sudo_error)) {
    return;
  }

  qWarning() << "SensorProcessManager: failed to delete conflicting route"
             << "192.168.1.0/24 dev enp4s0;"
             << "ip:" << QString::fromLocal8Bit(ip_error).trimmed()
             << "sudo:" << QString::fromLocal8Bit(sudo_error).trimmed();
}

SensorProcessManager::SensorProcessManager(const QString& display_name,
                                             QObject* parent)
  : QObject(parent)
  , process_(new QProcess(this))
  , display_name_(display_name)
{
  // Use enriched environment so all ROS packages can be found
  process_->setProcessEnvironment(enrichedEnvironment());

  // Keep channels separate: normal driver output is consumed silently while
  // diagnostics written to stderr remain visible.
  process_->setProcessChannelMode(QProcess::SeparateChannels);

  connect(process_,
          QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
          this, &SensorProcessManager::onProcessFinished);
  connect(process_, &QProcess::errorOccurred,
          this, &SensorProcessManager::onProcessError);
  connect(process_, &QProcess::readyReadStandardOutput,
          this, [this]() {
            // Drain routine roslaunch/driver output without forwarding it to
            // the GUI terminal. Not reading it could eventually block a busy
            // child process when the pipe buffer fills.
            process_->readAllStandardOutput();
          });
  connect(process_, &QProcess::readyReadStandardError,
          this, &SensorProcessManager::onReadyReadStderr);
}

SensorProcessManager::~SensorProcessManager() {
  if (process_->state() != QProcess::NotRunning) {
    stop();
  }
}

bool SensorProcessManager::start(const QString& program,
                                  const QStringList& args) {
  if (process_->state() != QProcess::NotRunning) {
    qWarning() << "SensorProcessManager[" << display_name_
               << "]: already running, ignoring start request";
    return false;
  }

  qDebug() << "SensorProcessManager[" << display_name_
           << "]: starting" << program << args.join(' ');

  // Refresh environment on each start (in case system env changed)
  process_->setProcessEnvironment(enrichedEnvironment());
  clearConflictingLidarRoute();

  process_->start(program, args);

  if (!process_->waitForStarted(5000)) {
    QString err = process_->errorString();
    qWarning() << "SensorProcessManager[" << display_name_
               << "]: failed to start:" << err;
    qWarning() << "  Command:" << program << args.join(' ');
    qWarning() << "  Check that '" << program
               << "' is installed and on the PATH.";
    emit errorOccurred("Failed to start: " + err);
    return false;
  }

  stopping_ = false;
  qDebug() << "SensorProcessManager[" << display_name_
           << "]: process started (pid:" << process_->processId() << ")";
  emit started();
  return true;
}

void SensorProcessManager::stop() {
  if (process_->state() == QProcess::NotRunning) {
    return;
  }

  qDebug() << "SensorProcessManager[" << display_name_
           << "]: stopping (pid:" << process_->processId() << ")...";

  stopping_ = true;

  // Send SIGINT for graceful shutdown
  process_->terminate();
  if (!process_->waitForFinished(10000)) {
    qWarning() << "SensorProcessManager[" << display_name_
               << "]: did not finish after SIGINT, sending SIGKILL";
    process_->kill();
    process_->waitForFinished(3000);
  }
  // onProcessFinished fires synchronously; stopping_ prevents error emission
}

bool SensorProcessManager::isRunning() const {
  return process_->state() != QProcess::NotRunning;
}

// --- Private slots ---

void SensorProcessManager::onProcessFinished(int exitCode,
                                              QProcess::ExitStatus status) {
  // Discard remaining routine output, but preserve diagnostics from stderr.
  process_->readAllStandardOutput();
  QByteArray remaining_error = process_->readAllStandardError();
  if (!remaining_error.isEmpty()) {
    qWarning() << "SensorProcessManager[" << display_name_
               << "]:" << QString::fromLocal8Bit(remaining_error).trimmed();
  }

  if (stopping_) {
    // Intentional stop — no error
    qDebug() << "SensorProcessManager[" << display_name_
             << "]: stopped (exit code" << exitCode << ")";
    stopping_ = false;
    emit stopped();
    return;
  }

  // Unexpected exit
  if (status == QProcess::CrashExit || exitCode != 0) {
    QString msg = QString("Process exited abnormally (code %1)")
                      .arg(exitCode);
    qWarning() << "SensorProcessManager[" << display_name_ << "]:" << msg;
    emit errorOccurred(msg);
  }

  emit stopped();
}

void SensorProcessManager::onProcessError(QProcess::ProcessError error) {
  Q_UNUSED(error);
  QString msg = process_->errorString();
  qWarning() << "SensorProcessManager[" << display_name_
             << "]: process error:" << msg;
  emit errorOccurred(msg);
}

void SensorProcessManager::onReadyReadStderr() {
  QByteArray data = process_->readAllStandardError();
  if (!data.isEmpty()) {
    qWarning() << "SensorProcessManager[" << display_name_
               << "]:" << QString::fromLocal8Bit(data).trimmed();
  }
}

}  // namespace das_gui

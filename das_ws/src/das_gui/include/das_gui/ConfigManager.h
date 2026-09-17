// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_CONFIG_MANAGER_H
#define DAS_GUI_CONFIG_MANAGER_H

#include <QObject>
#include <QString>
#include <QMap>
#include <QVariant>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace das_gui {

/**
 * @brief Configuration structure for a single sensor.
 */
struct SensorConfig {
  std::string name;
  QMap<QString, QVariant> params;  // key-value pairs from YAML
};

/**
 * @brief Configuration structure for recording settings.
 */
struct RecordingConfig {
  std::string default_directory;
  int max_file_size_mb = 2000;
  int max_duration_min = 30;
  std::string compression = "lz4";
  std::vector<std::string> topics;
};

/**
 * @brief GUI display settings.
 */
struct GuiConfig {
  std::string window_title = "Multi-Sensor DAS GUI";
  int update_rate = 30;        // Hz
  double plot_window_sec = 10.0;
  double lidar_max_range = 50.0;
};

/**
 * @brief Loads and manages configuration from YAML files.
 *
 * Loads config/das_gui_config.yaml via the ROS param server or
 * directly from the file system.
 */
class ConfigManager : public QObject {
  Q_OBJECT

public:
  static ConfigManager& instance();

  /**
   * @brief Load configuration from a YAML file path.
   * @param path Absolute path to das_gui_config.yaml
   * @return true on success
   */
  bool loadFromFile(const std::string& path);

  /**
   * @brief Load configuration from the ROS param server.
   * Expects params set under /das_gui/ namespace.
   * @return true on success
   */
  bool loadFromParamServer();

  /** @brief Accessors for parsed configuration. */
  const GuiConfig& guiConfig() const { return gui_config_; }
  const RecordingConfig& recordingConfig() const { return recording_config_; }
  const std::vector<SensorConfig>& sensors() const { return sensors_; }

  /** @brief Look up a sensor config by name (e.g. "fog_imu"). */
  const SensorConfig* sensorByName(const std::string& name) const;

  /** @brief Get a specific config value as a QVariant. */
  QVariant value(const QString& key, const QVariant& defaultValue = QVariant()) const;

signals:
  void configLoaded();
  void configError(const QString& message);

private:
  ConfigManager() = default;

  bool parseYaml(const YAML::Node& root);

  GuiConfig gui_config_;
  RecordingConfig recording_config_;
  std::vector<SensorConfig> sensors_;
  QMap<QString, QVariant> flat_values_;  // flattened key-value map
};

}  // namespace das_gui

#endif  // DAS_GUI_CONFIG_MANAGER_H

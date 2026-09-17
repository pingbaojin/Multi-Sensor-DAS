// Copyright (c) 2024 author:pbj
#include "das_gui/ConfigManager.h"
#include <ros/ros.h>
#include <ros/package.h>
#include <QFile>
#include <QTextStream>
#include <QDebug>
#include <fstream>

namespace das_gui {

ConfigManager& ConfigManager::instance() {
  static ConfigManager mgr;
  return mgr;
}

bool ConfigManager::loadFromFile(const std::string& path) {
  try {
    YAML::Node root = YAML::LoadFile(path);
    return parseYaml(root);
  } catch (const YAML::Exception& e) {
    emit configError(QString("YAML parse error: %1").arg(e.what()));
    qWarning() << "ConfigManager: failed to load" << path.c_str()
               << ":" << e.what();
    return false;
  }
}

bool ConfigManager::loadFromParamServer() {
  ros::NodeHandle nh("~");

  std::string config_path;
  if (!nh.getParam("config_file", config_path)) {
    // Try the default package path
    try {
      config_path = ros::package::getPath("das_gui") + "/config/das_gui_config.yaml";
    } catch (const ros::Exception& e) {
      emit configError("Cannot find das_gui package path");
      return false;
    }
  }

  return loadFromFile(config_path);
}

bool ConfigManager::parseYaml(const YAML::Node& root) {
  flat_values_.clear();
  sensors_.clear();

  // === GUI section ===
  if (root["gui"]) {
    auto g = root["gui"];
    gui_config_.window_title = g["window_title"].as<std::string>(
        gui_config_.window_title);
    gui_config_.update_rate = g["update_rate"].as<int>(gui_config_.update_rate);
    gui_config_.plot_window_sec = g["plot_window_seconds"].as<double>(
        gui_config_.plot_window_sec);
    gui_config_.lidar_max_range = g["pointcloud_max_range"].as<double>(
        gui_config_.lidar_max_range);

    flat_values_["gui.window_title"] =
        QString::fromStdString(gui_config_.window_title);
    flat_values_["gui.update_rate"] = gui_config_.update_rate;
    flat_values_["gui.plot_window_sec"] = gui_config_.plot_window_sec;
    flat_values_["gui.lidar_max_range"] = gui_config_.lidar_max_range;
  }

  // === Sensors section ===
  if (root["sensors"]) {
    auto sensors = root["sensors"];
    for (auto it = sensors.begin(); it != sensors.end(); ++it) {
      SensorConfig sc;
      sc.name = it->first.as<std::string>();
      auto node = it->second;

      // Flatten all key-value pairs
      for (auto kv = node.begin(); kv != node.end(); ++kv) {
        std::string key = kv->first.as<std::string>();
        YAML::Node val = kv->second;

        QString qkey = QString::fromStdString("sensors." + sc.name + "." + key);

        if (val.IsScalar()) {
          // Try int, double, bool, string
          std::string str_val = val.as<std::string>();
          try {
            int iv = val.as<int>();
            sc.params[qkey] = iv;
            flat_values_[qkey] = iv;
          } catch (...) {
            try {
              double dv = val.as<double>();
              sc.params[qkey] = dv;
              flat_values_[qkey] = dv;
            } catch (...) {
              if (str_val == "true" || str_val == "false") {
                bool bv = val.as<bool>();
                sc.params[qkey] = bv;
                flat_values_[qkey] = bv;
              } else {
                sc.params[qkey] = QString::fromStdString(str_val);
                flat_values_[qkey] = QString::fromStdString(str_val);
              }
            }
          }
        } else if (val.IsSequence()) {
          QStringList list;
          for (size_t i = 0; i < val.size(); ++i) {
            list.append(QString::fromStdString(val[i].as<std::string>()));
          }
          sc.params[qkey] = list;
          flat_values_[qkey] = list;
        }
      }
      sensors_.push_back(sc);
    }
  }

  // === Recording section ===
  if (root["recording"]) {
    auto r = root["recording"];
    recording_config_.default_directory =
        r["default_directory"].as<std::string>(recording_config_.default_directory);
    recording_config_.max_file_size_mb =
        r["max_file_size_mb"].as<int>(recording_config_.max_file_size_mb);
    recording_config_.max_duration_min =
        r["max_duration_min"].as<int>(recording_config_.max_duration_min);
    recording_config_.compression =
        r["compression"].as<std::string>(recording_config_.compression);

    if (r["topics"] && r["topics"].IsSequence()) {
      recording_config_.topics.clear();
      for (size_t i = 0; i < r["topics"].size(); ++i) {
        recording_config_.topics.push_back(r["topics"][i].as<std::string>());
      }
    }

    flat_values_["recording.default_directory"] =
        QString::fromStdString(recording_config_.default_directory);
    flat_values_["recording.max_file_size_mb"] = recording_config_.max_file_size_mb;
    flat_values_["recording.max_duration_min"] = recording_config_.max_duration_min;
    flat_values_["recording.compression"] =
        QString::fromStdString(recording_config_.compression);
  }

  emit configLoaded();
  qDebug() << "ConfigManager: loaded" << sensors_.size() << "sensors,"
           << recording_config_.topics.size() << "recording topics";
  return true;
}

const SensorConfig* ConfigManager::sensorByName(const std::string& name) const {
  for (const auto& s : sensors_) {
    if (s.name == name) return &s;
  }
  return nullptr;
}

QVariant ConfigManager::value(const QString& key,
                               const QVariant& defaultValue) const {
  return flat_values_.value(key, defaultValue);
}

}  // namespace das_gui

// Copyright (c) 2024 author:pbj
#include "das_gui/RosManager.h"
#include <ros/ros.h>
#include <QDebug>

namespace das_gui {

RosManager::RosManager() {}
RosManager::~RosManager() {
  shutdown();
}

RosManager& RosManager::instance() {
  static RosManager mgr;
  return mgr;
}

void RosManager::init(int argc, char** argv, const std::string& node_name) {
  if (initialized_) return;

  // Node handles (ros::init called in main before QApplication)
  nh_ = ros::NodeHandle();
  private_nh_ = ros::NodeHandle("~");

  ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME,
                                 ros::console::levels::Info);

  initialized_ = true;
  qDebug() << "RosManager initialized as node:" << node_name.c_str();
}

void RosManager::start() {
  if (!initialized_) return;

  // Use 2 spinner threads — enough for sensor callbacks without
  // overwhelming the CPU, while keeping a thread free for Qt.
  spinner_ = std::make_unique<ros::AsyncSpinner>(2);
  spinner_->start();
  qDebug() << "RosManager AsyncSpinner started (2 threads)";
}

void RosManager::shutdown() {
  if (spinner_) {
    spinner_->stop();
    spinner_.reset();
  }
  bridges_.clear();  // unique_ptr handles deletion
  initialized_ = false;
  qDebug() << "RosManager shut down";
}

}  // namespace das_gui

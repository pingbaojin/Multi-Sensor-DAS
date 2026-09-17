// Copyright (c) 2024 author:pbj
#include <QApplication>
#include <ros/ros.h>
#include <signal.h>
#include "das_gui/MainWindow.h"
#include "das_gui/RosManager.h"
#include "das_gui/ConfigManager.h"

// Global flag for signal handling
static volatile bool g_keep_running = true;

void signalHandler(int sig) {
  (void)sig;
  g_keep_running = false;
  QApplication::quit();
}

int main(int argc, char** argv) {
  // Register signal handlers before Qt event loop starts
  signal(SIGINT, signalHandler);
  signal(SIGTERM, signalHandler);

  // Initialize ROS (must happen before QApplication on some platforms)
  ros::init(argc, argv, "das_gui",
            ros::init_options::NoSigintHandler);

  // Create Qt application
  QApplication app(argc, argv);
  app.setApplicationName("DAS GUI");
  app.setApplicationVersion("1.0.0");
  app.setOrganizationName("DAS");

  // Initialize ROS manager
  auto& ros_mgr = das_gui::RosManager::instance();
  ros_mgr.init(argc, argv, "das_gui");
  ros_mgr.start();

  // Use a nested scope so MainWindow is destroyed BEFORE RosManager::shutdown().
  // This prevents SIGSEGV from Qt objects accessing ROS after it's been closed.
  int ret;
  {
    das_gui::MainWindow main_window;
    main_window.show();
    main_window.loadConfig();
    main_window.initRos();

    ret = app.exec();
    // main_window destructor runs here — all Qt/ROS subscribers cleaned up
  }

  // Now safe to shut down ROS (no Qt objects holding ROS resources)
  ros_mgr.shutdown();
  ros::shutdown();

  return ret;
}

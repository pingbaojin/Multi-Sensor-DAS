// Copyright (c) 2024 author:pbj
#include "das_gui/BagMergeDialog.h"
#include <QApplication>
#include <ros/time.h>

int main(int argc, char** argv) {
  ros::Time::init();
  QApplication app(argc, argv);
  app.setApplicationName("ROS Bag Merge Tool");
  app.setApplicationVersion("1.0.0");
  app.setOrganizationName("DAS");

  das_gui::BagMergeDialog dialog;
  dialog.show();
  return app.exec();
}

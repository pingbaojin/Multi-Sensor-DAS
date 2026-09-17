// Copyright (c) 2024 author:pbj
#ifndef DAS_GUI_GNSS_PANEL_H
#define DAS_GUI_GNSS_PANEL_H

#include "das_gui/SensorPanelWidget.h"
#include <QFormLayout>
#include <QLabel>
#include <sensor_msgs/NavSatFix.h>
#include <geometry_msgs/Point.h>

namespace das_gui {

/**
 * @brief Compact GNSS status panel showing latitude, longitude,
 * altitude, fix status, and FOG/GPS position comparison.
 */
class GnssPanel : public SensorPanelWidget {
  Q_OBJECT

public:
  explicit GnssPanel(QWidget* parent = nullptr);
  ~GnssPanel() = default;

public slots:
  void onGnss(const sensor_msgs::NavSatFixConstPtr& msg);
  void onFogPose(const geometry_msgs::PointConstPtr& msg);
  void onGpsPose(const geometry_msgs::PointConstPtr& msg);

private:
  void setupUi();
  static QString fixStatusString(int8_t status);

  QLabel *lat_, *lon_, *alt_;
  QLabel *fix_status_;
  QLabel *fog_lat_, *fog_lon_, *fog_alt_;
  QLabel *gps_lat_, *gps_lon_, *gps_alt_;
  QLabel *diff_lat_, *diff_lon_;
};

}  // namespace das_gui

#endif  // DAS_GUI_GNSS_PANEL_H

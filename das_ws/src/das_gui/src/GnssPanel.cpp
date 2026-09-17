// Copyright (c) 2024 author:pbj
#include "das_gui/GnssPanel.h"
#include <QVBoxLayout>

namespace das_gui {

GnssPanel::GnssPanel(QWidget* parent)
  : SensorPanelWidget("GNSS", parent)
{
  setupUi();
}

void GnssPanel::setupUi() {
  auto* layout = contentLayout();
  auto* form = new QFormLayout();

  // GNSS Fix
  lat_ = new QLabel("--", this);
  lat_->setStyleSheet("font-weight: bold;");
  form->addRow("Latitude:", lat_);

  lon_ = new QLabel("--", this);
  lon_->setStyleSheet("font-weight: bold;");
  form->addRow("Longitude:", lon_);

  alt_ = new QLabel("--", this);
  form->addRow("Altitude:", alt_);

  fix_status_ = new QLabel("No Fix", this);
  fix_status_->setStyleSheet("color: red; font-weight: bold;");
  form->addRow("Fix Status:", fix_status_);

  // FOG internal position
  auto* sep1 = new QLabel("FOG Position:", this);
  sep1->setStyleSheet("font-weight: bold; color: #888; margin-top: 4px;");
  form->addRow(sep1);

  fog_lat_ = new QLabel("--", this);
  form->addRow("  Lat:", fog_lat_);
  fog_lon_ = new QLabel("--", this);
  form->addRow("  Lon:", fog_lon_);
  fog_alt_ = new QLabel("--", this);
  form->addRow("  Alt:", fog_alt_);

  // GPS position
  auto* sep2 = new QLabel("GPS Position:", this);
  sep2->setStyleSheet("font-weight: bold; color: #888; margin-top: 4px;");
  form->addRow(sep2);

  gps_lat_ = new QLabel("--", this);
  form->addRow("  Lat:", gps_lat_);
  gps_lon_ = new QLabel("--", this);
  form->addRow("  Lon:", gps_lon_);
  gps_alt_ = new QLabel("--", this);
  form->addRow("  Alt:", gps_alt_);

  // Diff between FOG and GPS
  auto* sep3 = new QLabel("FOG-GPS Difference:", this);
  sep3->setStyleSheet("font-weight: bold; color: #888; margin-top: 4px;");
  form->addRow(sep3);

  diff_lat_ = new QLabel("--", this);
  form->addRow("  ΔLat:", diff_lat_);
  diff_lon_ = new QLabel("--", this);
  form->addRow("  ΔLon:", diff_lon_);

  layout->addLayout(form);
}

void GnssPanel::onGnss(const sensor_msgs::NavSatFixConstPtr& msg) {
  lat_->setText(QString::number(msg->latitude, 'f', 7) + "°");
  lon_->setText(QString::number(msg->longitude, 'f', 7) + "°");
  alt_->setText(QString::number(msg->altitude, 'f', 2) + " m");

  fix_status_->setText(fixStatusString(msg->status.status));
  switch (msg->status.status) {
    case sensor_msgs::NavSatStatus::STATUS_FIX:
    case sensor_msgs::NavSatStatus::STATUS_SBAS_FIX:
    case sensor_msgs::NavSatStatus::STATUS_GBAS_FIX:
      fix_status_->setStyleSheet("color: green; font-weight: bold;");
      break;
    default:
      fix_status_->setStyleSheet("color: red; font-weight: bold;");
      break;
  }

  setStatus(SensorStatus::OK);
}

void GnssPanel::onFogPose(const geometry_msgs::PointConstPtr& msg) {
  fog_lat_->setText(QString::number(msg->x, 'f', 7) + "°");
  fog_lon_->setText(QString::number(msg->y, 'f', 7) + "°");
  fog_alt_->setText(QString::number(msg->z, 'f', 2) + " m");
}

void GnssPanel::onGpsPose(const geometry_msgs::PointConstPtr& msg) {
  gps_lat_->setText(QString::number(msg->x, 'f', 7) + "°");
  gps_lon_->setText(QString::number(msg->y, 'f', 7) + "°");
  gps_alt_->setText(QString::number(msg->z, 'f', 2) + " m");

  // Compute difference if FOG pose is available
  if (fog_lat_->text() != "--") {
    double fog_lat_val = fog_lat_->text().remove("°").toDouble();
    double fog_lon_val = fog_lon_->text().remove("°").toDouble();
    double lat_diff = (msg->x - fog_lat_val) * 111320.0;  // meters approx
    double lon_diff = (msg->y - fog_lon_val) * 111320.0 * cos(fog_lat_val * M_PI / 180.0);
    diff_lat_->setText(QString::number(lat_diff, 'f', 2) + " m");
    diff_lon_->setText(QString::number(lon_diff, 'f', 2) + " m");
  }
}

QString GnssPanel::fixStatusString(int8_t status) {
  switch (status) {
    case sensor_msgs::NavSatStatus::STATUS_NO_FIX:  return "No Fix";
    case sensor_msgs::NavSatStatus::STATUS_FIX:     return "3D Fix";
    case sensor_msgs::NavSatStatus::STATUS_SBAS_FIX:return "SBAS Fix";
    case sensor_msgs::NavSatStatus::STATUS_GBAS_FIX:return "GBAS Fix";
    default: return "Unknown";
  }
}

}  // namespace das_gui

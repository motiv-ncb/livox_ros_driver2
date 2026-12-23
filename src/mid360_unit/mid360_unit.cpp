// vitomGUI: see mid360_unit.h. Built with -ffp-contract=off (CMakeLists.txt).
#include "mid360_unit/mid360_unit.h"

#include <cmath>
#include <sstream>

#include "livox_lidar_def.h"
#include "mid360_unit/mid360_field_json.hpp"
#include "rapidjson/stringbuffer.h"
#include "rapidjson/writer.h"

namespace livox_ros {

struct Mid360Unit::Impl {
  explicit Impl(const vitom::mid360::Field& field) : corrector(field) {}
  vitom::mid360::Corrector corrector;
  std::vector<vitom::mid360::Point> points;
};

Mid360Unit::Mid360Unit() {}
Mid360Unit::~Mid360Unit() {}

std::string Mid360Unit::Conflict(const UserLivoxLidarConfig& config) {
  // The field is of the points as the LiDAR measures them: anything the driver does to them first would be
  // corrected as if the LiDAR had measured it.
  const ExtParameter& e = config.extrinsic_param;
  if (e.roll != 0.0f || e.pitch != 0.0f || e.yaw != 0.0f || e.x != 0 || e.y != 0 || e.z != 0) {
    return "the field needs the cloud in the sensor's frame: set extrinsic_parameter to zeros";
  }
  if (config.pcl_data_type != kLivoxLidarCartesianCoordinateHighData) {
    return "the field needs the points in millimetres: set pcl_data_type: 1";
  }
  if (config.pattern_mode != kLivoxLidarScanPatternNoneRepetive) {
    return "the field was fitted on the non-repetitive scan pattern: set pattern_mode: 0";
  }
  return "";
}

bool Mid360Unit::Load(const std::string& path, std::string& msg) {
  impl_.reset();
  vitom::mid360::Field field;
  std::string error;
  if (!vitom::mid360::load_field(path, field, error)) {
    msg = "mid360 unit " + error;
    return false;
  }
  lidar_serial_ = field.lidar_serial;
  impl_.reset(new Impl(field));
  std::ostringstream what;
  what << "mid360 unit " << (field.serial.empty() ? "(no serial)" : field.serial)
       << (field.label.empty() ? "" : " '" + field.label + "'") << " (" << path << "): field of LiDAR "
       << field.lidar_serial << ", fitted " << field.created << ", applied to points from " << field.rmin
       << " to " << field.rmax << " m";
  if (field.ang_rmax > field.rmax) {
    what << " (its angles to " << field.ang_rmax << " m)";
  }
  if (field.common.present()) {
    what << ", and common terms on " << field.common.knots_deg.size() << " elevation knots";
    if (!field.common.created.empty()) {
      what << ", fitted " << field.common.created;
    }
    what << ", applied from " << field.common.rmin << " m";
    if (std::isfinite(field.common.rmax)) {
      what << " to " << field.common.rmax << " m";
    }
  }
  if (vitom::mid360::fused_multiply_add()) {
    what << "; built with fused multiply-add: the last digit may differ from lidar_calib's";
  }
  msg = what.str();
  return true;
}

void Mid360Unit::Correct(std::vector<PointXyzlt>& points) {
  if (!impl_) {
    return;
  }
  // As lidar_calib reads a recorded cloud: the point's time in seconds from the nanoseconds the message
  // carries as a double, its reflectivity as a double.
  std::vector<vitom::mid360::Point>& work = impl_->points;
  work.resize(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const PointXyzlt& p = points[i];
    vitom::mid360::Point& q = work[i];
    q.x = p.x;
    q.y = p.y;
    q.z = p.z;
    q.t = static_cast<double>(p.offset_time) * 1e-9;
    q.inten = static_cast<double>(p.intensity);
    q.line = p.line;
    q.tag = p.tag;
  }
  impl_->corrector.correct(work);
  for (size_t i = 0; i < points.size(); ++i) {
    points[i].x = work[i].x;
    points[i].y = work[i].y;
    points[i].z = work[i].z;
  }
}

std::string Mid360Unit::Status(const std::string& reported_serial) const {
  rapidjson::StringBuffer buffer;
  rapidjson::Writer<rapidjson::StringBuffer> w(buffer);
  w.StartObject();
  w.Key("applied");
  w.Bool(impl_ != nullptr);
  w.Key("lidar_serial");
  w.String(reported_serial.c_str());
  if (impl_) {
    const vitom::mid360::Field& field = impl_->corrector.field();
    w.Key("format");
    w.String(field.format.c_str());
    w.Key("unit");
    w.StartObject();
    w.Key("serial");
    w.String(field.serial.c_str());
    w.Key("label");
    w.String(field.label.c_str());
    w.EndObject();
    w.Key("field");
    w.StartObject();
    w.Key("created");
    w.String(field.created.c_str());
    w.Key("source_sha256");
    w.String(field.source_sha256.c_str());
    if (field.ang_rmax > field.rmax) {
      w.Key("angular_rmax_m");
      w.Double(field.ang_rmax);
    }
    if (field.common.present()) {  // format 2: the common terms went on the cloud too
      w.Key("common");
      w.StartObject();
      w.Key("created");
      w.String(field.common.created.c_str());
      w.Key("source_sha256");
      w.String(field.common.source_sha256.c_str());
      w.Key("knots");
      w.Uint(static_cast<unsigned>(field.common.knots_deg.size()));
      w.EndObject();
    }
    w.EndObject();
  }
  w.EndObject();
  return buffer.GetString();
}

std::string Mid360Unit::RawStatus(const std::string& reported_serial) {
  return Mid360Unit().Status(reported_serial);
}

}  // namespace livox_ros

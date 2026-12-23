// vitomGUI: the calibration of one Livox Mid-360 / Mid-360S unit, applied to every cloud before it is published.
//
// The unit file (format lidar_calib/mid360-unit/1 or /2) holds the LiDAR's field of sensor errors, fitted against a
// TLS by lidar_calib (`lidar_calib.py mid360 fit`); format 2 adds the common terms, a second correction shared by
// the LiDAR's 4 lines. mid360_field.hpp is a port of lidar_calib's offline tool
// (`mid360 apply`), operation by operation, so the driver publishes the cloud the tool writes: bit for bit, when
// this file is built without fused multiply-add (-ffp-contract=off, set in CMakeLists.txt) and without
// -ffast-math, which the port refuses.
//
// A unit file is of one LiDAR and of the cloud in the sensor's own frame: the driver refuses to start with
// settings that would change the points before the field (Conflict), and to publish the cloud of a LiDAR that
// reports another serial number than the file's, at its connection or while it runs (Lds::VerifyMid360Unit,
// Lds::SameMid360).
#ifndef LIVOX_ROS_DRIVER2_MID360_UNIT_H_
#define LIVOX_ROS_DRIVER2_MID360_UNIT_H_

#include <memory>
#include <string>
#include <vector>

#include "comm/comm.h"

namespace livox_ros {

class Mid360Unit {
 public:
  Mid360Unit();
  ~Mid360Unit();

  // Why the field cannot be applied with these driver settings of the LiDAR, or "" when it can.
  static std::string Conflict(const UserLivoxLidarConfig& config);

  // Loads the unit file. False, with why in msg, for a file that cannot be applied; true, with one line that
  // says what was loaded, otherwise.
  bool Load(const std::string& path, std::string& msg);

  // The serial number the LiDAR of this file reports.
  const std::string& lidar_serial() const { return lidar_serial_; }

  // Corrects the points of one cloud in place: the points of one published message, in the sensor's frame.
  // Clouds of one LiDAR, in time order, from one thread.
  void Correct(std::vector<PointXyzlt>& points);

  // What /lidar_calibration says of a cloud corrected with this file, as JSON.
  std::string Status(const std::string& reported_serial) const;
  // And of a cloud published as the LiDAR gave it.
  static std::string RawStatus(const std::string& reported_serial);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::string lidar_serial_;
};

}  // namespace livox_ros

#endif  // LIVOX_ROS_DRIVER2_MID360_UNIT_H_

//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

// livox lidar data source

#ifndef LIVOX_ROS_DRIVER_LDS_H_
#define LIVOX_ROS_DRIVER_LDS_H_

#include <atomic>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "comm/semaphore.h"
#include "comm/comm.h"
#include "comm/cache_index.h"
#include "mid360_unit/mid360_unit.h"

namespace livox_ros {
/**
 * Lidar data source abstract.
 */
class Lds {
 public:
  Lds(const double publish_freq, const uint8_t data_src);
  virtual ~Lds();

  void StorageImuData(ImuData* imu_data);
  void StoragePointData(PointFrame* frame);
  void StorageLvxPointData(PointFrame* frame);

  int8_t GetHandle(const uint8_t lidar_type, const PointPacket* lidar_point);
  void PushLidarData(PointPacket* lidar_data, const uint8_t index, const uint64_t base_time);

  static void ResetLidar(LidarDevice *lidar, uint8_t data_src);
  static void SetLidarDataSrc(LidarDevice *lidar, uint8_t data_src);
  void ResetLds(uint8_t data_src);

  void RequestExit();

  bool IsAllQueueEmpty();
  bool IsAllQueueReadStop();

  void CleanRequestExit() { request_exit_ = false; }
  bool IsRequestExit() { return request_exit_; }
  virtual void PrepareExit(void);

  // get publishing frequency
  double GetLdsFrequency() { return publish_freq_; }

  // vitomGUI: the LiDAR's core temperature, in degrees Celsius, as it pushes its
  // state. Kept by the SDK's thread, published by the IMU's (Lddc).
  void PushTemperature(uint8_t index, double celsius);
  bool PopTemperature(uint8_t& index, double& celsius);

  // vitomGUI: a Mid-360's unit file (mid360_unit_path of its lidar_configs entry) is of one LiDAR. Both are
  // called when a LiDAR says who it is: false, with why, when its unit file is of another one.
  enum Mid360UnitState { kMid360UnitNone = 0, kMid360UnitWaiting, kMid360UnitVerified, kMid360UnitRefused };
  // At its connection, with the serial number of its reply to the search. Its cloud is published only once
  // this said true (Lddc).
  bool VerifyMid360Unit(uint8_t index, uint8_t dev_type, const std::string& serial, std::string& why);
  // With the serial number in the state it pushes while it runs: is it still that LiDAR?
  bool SameMid360(uint8_t index, const std::string& pushed_serial, std::string& why);
  // The serial number the LiDAR reported, or "" before it did.
  std::string ReportedSerial(uint8_t index);

 public:
  std::unique_ptr<Mid360Unit> mid360_units_[kMaxSourceLidar]; /**< vitomGUI: set before any thread runs. */
  std::atomic<int> mid360_unit_states_[kMaxSourceLidar];
  std::string mid360_unit_error_;       /**< vitomGUI: why the driver must not start, or empty. */
  uint8_t lidar_count_;                 /**< Lidar access handle. */
  LidarDevice lidars_[kMaxSourceLidar]; /**< The index is the handle */
  Semaphore pcd_semaphore_;
  Semaphore imu_semaphore_;
  static CacheIndex cache_index_;
 protected:
  double publish_freq_;
  uint8_t data_src_;
 private:
  volatile bool request_exit_;
  std::mutex temperature_mutex_;
  std::deque<std::pair<uint8_t, double>> temperatures_;
  std::mutex reported_serial_mutex_;
  std::string reported_serials_[kMaxSourceLidar];
};

}  // namespace livox_ros

#endif // LIVOX_ROS_DRIVER_LDS_H_

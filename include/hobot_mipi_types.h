// Copyright (c) 2026 Horizon Robotics.
// SPDX-License-Identifier: Apache-2.0

#ifndef HOBOT_MIPI_TYPES_H_
#define HOBOT_MIPI_TYPES_H_

// What the camera code needs from the program it is built into, under names
// that are the same in both builds. The ROS node is the original build; the
// core library (HOBOT_MIPI_CAM_CORE_BUILD, ROS-free) is built from the same
// sources and stands on hobot_core alone.

#ifdef HOBOT_MIPI_CAM_CORE_BUILD

#include "hobot/core/camera_calib.h"

#else

// The ROS headers. Only the ROS build reads that file; the core library never
// reaches it, which is how the isolation gate tells the two apart.
#include "with_ros/hobot_mipi_cam_with_ros.hpp"

#endif

namespace mipi_cam {

#ifdef HOBOT_MIPI_CAM_CORE_BUILD

// The calibration of a camera. hobot_core has the same fields as the ROS
// message, so the calibration code only changes the type name.
using CameraInfo = hobot::CameraCalibInfo;

// A time, with the two fields the ROS message has (builtin_interfaces/Time).
struct TimeStamp {
  int32_t sec = 0;
  uint32_t nanosec = 0;
};

// The names of the distortion models, with the values sensor_msgs uses.
namespace distortion_models {
constexpr const char PLUMB_BOB[] = "plumb_bob";
constexpr const char RATIONAL_POLYNOMIAL[] = "rational_polynomial";
constexpr const char EQUIDISTANT[] = "equidistant";
}  // namespace distortion_models

// A library is stopped through its own Stop(); nothing outside it can switch
// it off, so as far as the code is concerned the program always runs.
inline bool HostIsRunning() { return true; }

#else

using CameraInfo = sensor_msgs::msg::CameraInfo;
using TimeStamp = builtin_interfaces::msg::Time;
namespace distortion_models = ::sensor_msgs::distortion_models;

// In a ROS process that is rclcpp::ok(): false once shutdown has begun.
inline bool HostIsRunning() { return rclcpp::ok(); }

#endif

}  // namespace mipi_cam

#endif  // HOBOT_MIPI_TYPES_H_

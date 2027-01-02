// Copyright (c) 2026 Horizon Robotics.
// SPDX-License-Identifier: Apache-2.0

#ifndef HOBOT_MIPI_CAM_WITH_ROS_HPP_
#define HOBOT_MIPI_CAM_WITH_ROS_HPP_

// The ROS headers the camera code needs when it is built into the ROS node.
// Only the ROS build includes this file; the core library
// (HOBOT_MIPI_CAM_CORE_BUILD) never reaches it. Nothing in include/with_ros/
// belongs to the core library.

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/distortion_models.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

#endif  // HOBOT_MIPI_CAM_WITH_ROS_HPP_

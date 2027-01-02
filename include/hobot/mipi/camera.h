// Copyright (c) 2026 Horizon Robotics.
// SPDX-License-Identifier: Apache-2.0

#ifndef HOBOT_MIPI_CAMERA_H_
#define HOBOT_MIPI_CAMERA_H_

#include <cstdint>
#include <memory>
#include <string>

#include "hobot/core/media.h"
#include "hobot/core/status.h"
#include "hobot/mipi/export.h"

namespace hobot {
namespace mipi {

// How the camera is set up (spec D7). These are the parameters of the ROS
// node of mipi_cam as plain values, with the same defaults; the ones the
// single main stream of one camera needs. Dual cameras, the sub stream and
// the IMU are not part of the core library yet.
struct CameraConfig {
  // The sensor, by the name it is known as (for example "sc132gs-1280p" or
  // "imx219-30fps"). Empty: the sensor is found automatically.
  std::string video_device;
  // MIPI host the sensor sits on, 0 to 3.
  int channel = 0;
  // Size the camera is to give its frames in.
  uint32_t image_width = 1088;
  uint32_t image_height = 1280;
  int framerate = 30;
  // "sensor": the time the sensor captured the frame. "realtime": the system
  // time when the frame arrived. This is what VideoFrame::timestamp_ns holds.
  std::string frame_ts_type = "sensor";
  // A calibration file for the camera; empty for none.
  std::string camera_calibration_file_path;
  // A ready-made GDC configuration; empty for none.
  std::string gdc_bin_file;
  // Whether the frames go through the geometric distortion correction.
  bool gdc_enable = true;
  // Rotation of the image by the GDC, in degrees: 0, 90, 180 or 270.
  double rotation = 0.0;
  // External trigger through the LPWM.
  bool lpwm_enable = false;
};

// What the camera turned out to be once it is initialized.
struct CameraInfo {
  uint32_t image_width = 0;
  uint32_t image_height = 0;
  std::string sensor_type;
};

// Hands out the frames of one MIPI camera (spec D7), pull mode. A push mode
// (frame callback) may be added later; the two will be exclusive.
//
// Every call reports through Status; nothing here ends the process.
//
// Thread-safety: GetFrame() from any thread, one call at a time. The other
// calls from any thread; Stop() waits for a GetFrame() that is running, which
// ends by itself.
class HOBOT_MIPI_CAM_CORE_API Camera {
 public:
  virtual ~Camera() = default;

  // Creates a camera. Nothing is touched until Init() is called.
  static std::unique_ptr<Camera> Create();

  // Brings the camera up to where frames could flow: the environment, the
  // calibration, the pipeline. Fails with kInvalidArgument on a configuration
  // that is out of range, with kInternal when the hardware refuses. Calling
  // it again changes nothing.
  virtual Status Init(const CameraConfig& config) = 0;

  // The size and the sensor the camera was brought up with; valid after
  // Init(), kNotInitialized before.
  virtual Status GetInfo(CameraInfo* info) const = 0;

  // Starts the frames.
  virtual Status Start() = 0;

  // Waits up to `timeout_ms` for the next frame of the main stream and copies
  // it into `frame`: NV12, tightly packed, with frame_id counting from 1 and
  // timestamp_ns the camera's time of the frame. The frame owns its bytes and
  // may be held as long as needed.
  //   kTimeout when no frame came in time. kStopped once Stop() has been
  //   called. kNotInitialized before Init(), kNoMemory when there is no buffer
  //   for the frame.
  virtual Status GetFrame(hobot::VideoFrame* frame, int timeout_ms) = 0;

  // Stops the frames and wakes GetFrame(). The pipeline stays as it is, so
  // Start() goes on where Stop() left off.
  virtual Status Stop() = 0;

  // Stops the frames if they run and takes the pipeline down. Init() may be
  // called afterwards.
  virtual Status DeInit() = 0;
};

}  // namespace mipi
}  // namespace hobot

#endif  // HOBOT_MIPI_CAMERA_H_

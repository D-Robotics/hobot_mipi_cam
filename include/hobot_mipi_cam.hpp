// Copyright (c) 2024，D-Robotics.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MIPI_MIPI_CAM_HPP_
#define MIPI_MIPI_CAM_HPP_

#include "sensor_msgs/msg/camera_info.hpp"

#include <string>
#include <vector>
#include <sstream>
#include <memory>
#include <functional>

#include "hobot_mipi_comm.hpp"
#include "hobot_mipi_cap.hpp"
#include "hobot_mipi_calibration.hpp"

namespace mipi_cam
{
class MipiCam
{
 public:
  MipiCam() {}
  virtual ~MipiCam() {}

  static std::shared_ptr<MipiCam> create_mipicam();

  // 初始化摄像机
  // 输入参数：para是node传入的参数，包括sensor类型、名称，图像的宽、高等等。
  // 返回值：0，初始化成功，-1，初始化失败。
  virtual int init(std::shared_ptr<struct NodePara> para) = 0;

  // 反初始化摄像机；
  // 返回值：0，反初始化成功；-1，反初始化失败。
  virtual int deInit() = 0;

  // 启动摄像机的码流；
  // 返回值：0，启动成功；-1，启动失败。
  virtual int start() = 0;

  // 停止摄像机的码流；
  // 返回值：0，停止成功；-1，停止失败。
  virtual int stop() = 0;

  // grabs a new image from the camera
  virtual bool getImage(
    builtin_interfaces::msg::Time & stamp,
    std::string & encoding,
    uint32_t & height, uint32_t & width, uint32_t & step,
    std::vector<uint8_t> & data, std::string channel) = 0;

  // grabs a new hbmem's image hbmem from the camera
  virtual bool getImageMem(
    // uint64_t & stamp,
    builtin_interfaces::msg::Time & stamp,
    std::array<uint8_t, 12> & encoding,
    uint32_t & height, uint32_t & width, uint32_t & step,
    std::array<uint8_t, 6220800> & data, uint32_t & data_size, std::string channel) = 0;

  // gen camera calibration
  virtual bool getCamCalibration(sensor_msgs::msg::CameraInfo& cam_info,
               const std::string &file_path) = 0;
  virtual bool getDualCamCalibration(sensor_msgs::msg::CameraInfo &cam_info_l,
                sensor_msgs::msg::CameraInfo &cam_info_r, const std::string &file_path) = 0;

  virtual bool getDualCamCalibrationSub(sensor_msgs::msg::CameraInfo &cam_info_l,
                                     sensor_msgs::msg::CameraInfo &cam_info_r, const std::string &file_path) = 0;

  virtual bool isCapturing() = 0;

  // 注册主码流帧时间戳钩子（camera-IMU 时间同步用）：
  // S100/X5 实现里每帧主码流（双目取左目，即 pipe 0）采集完成时以该帧的
  // VideoBuffer::timestamp（输出域帧戳，与发布图像 header.stamp 同值同域）
  // 和 VideoBuffer::lock_ts_ns（锁相域/NTP 免疫帧戳：内核 mono 帧戳或
  // LPWM 触发沿；0 = 未提供）调用 hook。
  // 其他平台默认 no-op。须在 start() 之后注册（采集线程已在运行）。
  virtual void setFrameTsHook(
      std::function<void(uint64_t /*frame_ts_ns(输出域)*/,
                         uint64_t /*lock_ts_ns(NTP免疫锁相域, 0=未提供)*/)> hook) {
    (void)hook;
  }
};

}  // namespace mipi_cam

#endif  // MIPI_MIPI_CAM_HPP_

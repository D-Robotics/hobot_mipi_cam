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

#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <string>
#include <memory>

#include <functional>

#include "imu_base.hpp"
#include "event_device.hpp"
#include "i2c_fifo_device.hpp"

#include "hobot_mipi_calibration.hpp"

using mipi_cam::Imu_params;
namespace imu_sensor
{

class ImuManager {
 public:
  ImuManager() {}
  virtual ~ImuManager() {}

  int init_sensor(std::string sensor_type);
  int read_sensor_data(ImuData_T* data);
  void release_sensor();

  /// 当前 IMU 数据通路（eval 探针用）："event"/"iio"/"split"/"none"
  std::string source_name() const;
  /// 配置 IMU 采样率（Hz），须在 init_sensor() 前调用；0 = 沿用驱动默认。
  /// event 通路转给 event_device；I2C 兜底通路作为 ODR（模型不支持时降 200）。
  void set_sample_rate(int hz) { sample_rate_hz_ = hz; }

  /// 配置 IMU 读取线程实时优先级（SCHED_FIFO 1-99；0 = 保持普通调度），
  /// 须在 init_sensor() 前调用。统一转给两个后端的读取线程
  /// （event_device::pollThread / i2c_fifo_device::pollThread，见
  /// thread_priority.hpp）；发布线程由节点侧自行设置，不经本类
  void set_thread_priority(int prio) { thread_prio_ = prio; }

  /// 配置 I2C 兜底后端（bus/addr/odr/主码流帧周期/FSYNC 握手），须在
  /// init_sensor() 前调用
  void set_i2c_config(const I2cImuConfig &cfg) { i2c_cfg_ = cfg; }

  /// 注册 I2C 后端的 FSYNC 握手完成回调（i2c_cfg_.fsync_handshake 时生效；
  /// 须在 init_sensor() 前调用）。回调在轮询线程触发，只做轻量通知
  void set_i2c_handshake_cb(std::function<void()> cb) { i2c_handshake_cb_ = std::move(cb); }

  /// I2C 后端 FSYNC 握手是否完成（非握手配置/非 I2C 后端恒 true）
  bool i2c_handshake_done() const;

  /// 放弃 FSYNC 握手等待（超时回落 soft：轮询线程停止丢批，采集时刻
  /// 时间戳起步、FSYNC 出现仍自动升级锁相）
  void abandon_i2c_handshake() {
    if (i2c_handle_ != nullptr) {
      i2c_handle_->abandon_fsync_handshake();
    }
  }

  /// 喂 master（相机帧）时间戳给 I2C 后端的时间戳跟踪器；其他后端为
  /// no-op。由采集层帧钩子（主码流/左目）每帧调用。双载荷：lock_ts 为
  /// 锁相域（NTP 免疫）帧戳，out_ts 为输出域（图像发布域）帧戳——
  /// 两者为同一帧事件的两域测量，offset 逐帧实测换算
  void update_master_timestamp_ns(uint64_t lock_ts, uint64_t out_ts);

  /// 当前实际使用的后端名："event" / iio 族名 / "i2c:<model>"；未初始化为空
  const std::string &imu_backend_name() const { return backend_name_; }

  /// 当前是否运行在 I2C 兜底后端（用于决定是否注册帧时间戳钩子）
  bool isI2cBackend() const;

  std::shared_ptr<imu_base> createImuDevice(const std::string &dev_name);

  bool loadCalibrationFromEeprom();

  /// 是否已有有效标定数据
  bool hasValidCalibration() const { return has_valid_calibration_; }
  /// 获取 IMU 标定参数（const 引用，零拷贝）
  const Imu_params &getCalibParams() const { return imu_calib_params_; }

private:
  int auto_detect_iio_devices();
  int auto_detect_input_devices();
  int tryInitEvent();
  // event 通道卡死后的 IIO 原方式兜底（read_sensor_data 降级路径调用）
  void init_iio_fallback();
  // I2C FIFO 轮询兜底：内核驱动未注册（无 event/IIO 节点）或 imu_type="i2c" 强制
  int tryInitI2c();

  //std::map<std::string,std::string> devices_map_;
  std::map<std::string,std::vector<DeviceInfo_T>> devices_map_;
  std::shared_ptr<imu_base> imu_handle;
  // event 路径的实例（降级判断用；非 event 路径为空）
  std::shared_ptr<event_device> event_handle_;
  // I2C 路径的实例（master 时间戳转发用；非 I2C 路径为空）
  std::shared_ptr<i2c_fifo_device> i2c_handle_;
  bool degraded_to_iio_ = false;

  // event 通路的目标采样率（Hz），init_sensor 时转给 event_device
  int sample_rate_hz_ = event_device::kDefaultSampleRateHz;

  // 读取线程 SCHED_FIFO 优先级（set_thread_priority / init_sensor 前生效）
  int thread_prio_ = 0;

  // I2C 兜底后端配置（set_i2c_config / init_sensor 前生效）
  I2cImuConfig i2c_cfg_;

  // I2C 后端 FSYNC 握手完成回调（set_i2c_handshake_cb / init_sensor 前注册）
  std::function<void()> i2c_handshake_cb_;

  // 当前后端名（日志可观察自动检测优先级）
  std::string backend_name_;

  Imu_params imu_calib_params_;
  bool has_valid_calibration_ = false;
};
}

#endif // SENSOR_MANAGER_H

// Copyright (c) 2026，D-Robotics.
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

#ifndef HOBOT_IMU_I2C_FIFO_DEVICE_HPP_
#define HOBOT_IMU_I2C_FIFO_DEVICE_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "imu_base.hpp"
#include "soft_anchor_tracker.hpp"
// 完整包含（非前向声明）：ImuManager 中 make_shared<i2c_fifo_device> 会在
// 该 TU 内实例化析构（控制块内联销毁），unique_ptr<dsc::imu::Imu> 需完整类型
#include "devices/imu/imu.hpp"

namespace imu_sensor
{

/// I2C FIFO 轮询后端配置（经 ImuManager::set_i2c_config 在 init_sensor 前传入）。
/// 总线/地址不配置：init 时对具体设备探测（枚举 /dev/i2c-N × addr {0x68,0x69}）
struct I2cImuConfig {
  int odr_hz = 0;             ///< 来自 imu_sample_rate；0 = 默认 200
  uint16_t accel_fsr_g = 16;  ///< 与 event 路径量程一致（跨通路可比）
  uint16_t gyro_fsr_dps = 2000;
  uint8_t bw_sel = 1;
  /// VIN 帧周期 ns：(1000000U/max(framerate,sub_framerate))*1000U 整µs 截断
  uint32_t master_cycle_ns = 0;
  /// SDK 启动握手（lpwm_enable=true 时置位，对齐 SDK imu_thread_func 的
  /// camera_released）：读到"末包带 FSYNC 的批"前丢弃所有批并经
  /// handshake_done_cb 通知（节点以此放行相机 start）。握手保证首个
  /// FSYNC 早于首个 master（inner tracker 首个 FSYNC 分支的除零防护）
  bool fsync_handshake = false;
  /// 锁相域→输出域换算偏移初值（ns）：采集时刻模式首个 master 帧之前
  /// 的 IMU 戳换算后端自管（种子 + 批间 NTP 步进监测，见
  /// SoftAnchorTracker::note_rt_offset_sample）；节点仅按 frame_ts_type
  /// 提供 realtime 域标记与初值种子
  int64_t out_offset_seed_ns = 0;
  /// 输出域是否 REALTIME（frame_ts_type=realtime）：采集时刻模式据此
  /// 启用批间 NTP 校时步进监测
  bool out_domain_realtime = false;
  /// 轮询线程 SCHED_FIFO 优先级（1-99；0 = 保持普通调度）。
  /// 1ms 轮询节拍对调度延迟敏感，默认随 imu_rt_prio 提实时优先级
  int thread_prio = 0;
};

/**
 * @brief 用户态 I2C FIFO 轮询 IMU 后端（RDK-Stereo-Camera-SDK 移植）。
 *
 * 适用场景：内核 inv_icm42688 驱动未注册/未 probe（无 DRDY 中断线）的板子。
 * 经 /dev/i2c-N 以 1ms 节拍轮询 ICM 系列 IMU 的硬件 FIFO（stream-to-FIFO，
 * 批量 ≤128 包/次）。时间戳双域 + 两级：
 *  - 锁相域 = CLOCK_MONOTONIC 系内核时钟（NTP 免疫），输出域 = 图像
 *    帧戳域（frame_ts_type）；逐帧实测 (out−lock) 偏移换算（见
 *    SoftAnchorTracker），NTP 校时对锁相环零影响
 *  - LPWM 未启动（无 FSYNC 包，默认）：采集时刻时间戳——本批最新样本
 *    取 FIFO 读取完成时刻（CLOCK_MONOTONIC，锁相域）+ 当前输出域偏移，
 *    批内更早样本按采样周期回推；周期按读取区间实测收敛。不依赖相机帧。
 *  - LPWM 已启动且接到 IMU FSYNC（FIFO 出现 FSYNC 包）：自动升级为 SDK
 *    全锁相模式，master 为主码流（双目取左目）锁相域帧时间戳（内核
 *    mono / LPWM 触发沿），输出加偏移落到图像戳域。
 *
 * 线程模型与契约对齐 event_device：
 *  - 内部 1ms 轮询线程（生产者）：I2C 读 → 时间戳 → 单位换算 →
 *    有界 deque（64，drop-oldest ≈320ms@200Hz）
 *  - read_data()（消费者，节点 IMU 线程）：100ms 有界阻塞，成功返回 0，
 *    超时返回 -1 且不触碰输出
 *
 * 故障语义（锁存报错）：硬件 FIFO 满（采样已丢，时间连续性破坏）或连续
 * I2C 失败 >2s → 停止轮询线程 + ERROR 日志 + isStalled() 可查，等进程重启；
 * 瞬时 I2C 读失败容忍重试（SDK 原行为）。
 *
 * I2C 占用安全：dsc::imu::Imu 底层用 I2C_SLAVE_FORCE，可从已绑定内核驱动的
 * 地址上抢占——扫描阶段先检查 /sys/bus/i2c/devices/<bus>-<addr>/driver 符号
 * 链接，有驱动绑定的 (bus, addr) 一律跳过。
 */
class i2c_fifo_device : public imu_base {
 public:
  i2c_fifo_device() = default;
  ~i2c_fifo_device() override;

  // imu_base 接口
  int init() override;
  int read_data(ImuData_T *imu_data) override;
  int deinit() override;
  int set_path(std::vector<DeviceInfo_T> &dev_info) override;  // 接口桩：I2C 用 set_config

  /// 配置参数，须在 init() 前调用（幂等覆盖）
  void set_config(const I2cImuConfig &cfg);

  /// 注册 FSYNC 握手完成回调（cfg.fsync_handshake 时生效；须在 init() 前
  /// 调用）。回调在轮询线程上下文触发，只应做轻量通知（置标志/notify cv），
  /// 不得阻塞——相机 start 等重活由等待方线程执行
  void set_handshake_done_cb(std::function<void()> cb) {
    handshake_done_cb_ = std::move(cb);
  }

  /// FSYNC 握手是否已完成（cfg.fsync_handshake=false 时恒为 true）
  bool handshake_done() const {
    return !cfg_.fsync_handshake || handshake_done_.load(std::memory_order_acquire);
  }

  /// 放弃握手等待（节点侧超时回落 soft 用）：置位后轮询线程停止丢批，
  /// 走常规路径（采集时刻时间戳起步，FSYNC 出现仍自动升级锁相）
  void abandon_fsync_handshake() {
    handshake_done_.store(true, std::memory_order_release);
  }

  /// 采集线程每帧调用，喂 master（相机帧）时间戳：
  /// lock_ts = 锁相域（NTP 免疫）帧戳，out_ts = 输出域（图像发布域）帧戳，
  /// 两者为同一帧事件的两域测量。offset 逐帧实测，锁相环只吃 lock_ts
  void update_master_timestamp_ns(uint64_t lock_ts, uint64_t out_ts);

  const char *model_name() const { return model_name_.c_str(); }
  int resolved_bus() const { return resolved_bus_; }
  int resolved_addr() const { return resolved_addr_; }
  int resolved_odr_hz() const { return resolved_odr_hz_; }
  /// 锁存错误（FIFO 满或 I2C 丢失）后为 true；诊断用
  bool isStalled() const { return latched_error_.load(); }

 private:
  void pollThread();
  int scanAndOpen();       // 总线/地址探测（/dev/i2c-N × 0x68/0x69）+ 驱动绑定守卫 + WHO_AM_I
  int configureSensor();   // ImuConfig → init()（ODR 兜底）+ 群延迟（start 前读）
  void flushQueue();       // 时间线重置后清空软件队列
  void pushSample(const ImuData_T &sample);

  I2cImuConfig cfg_;
  std::unique_ptr<dsc::imu::Imu> imu_;   // 仅轮询线程访问（group_delay 例外：start 前）

  std::unique_ptr<SoftAnchorTracker> tracker_;
  uint64_t group_delay_ns_ = 0;
  double accel_scale_ = 0.0;   // fsr_g × 9.80665 / 32768
  double gyro_scale_ = 0.0;    // fsr_dps × π/180 / 32768

  std::string model_name_;
  int resolved_bus_ = -1;
  int resolved_addr_ = -1;
  int resolved_odr_hz_ = 0;

  std::atomic<bool> is_running_{false};
  std::atomic<bool> latched_error_{false};
  bool initialized_ = false;
  std::shared_ptr<std::thread> poll_thread_;

  // FSYNC 握手（cfg_.fsync_handshake）：pollThread 检测"末包带 FSYNC 的批"
  // 后置位并通知（轻量回调）；节点超时回落时从外部置位（abandon）
  std::atomic<bool> handshake_done_{false};
  std::function<void()> handshake_done_cb_;

  std::mutex mtx_;                 // 仅保护 que_
  std::condition_variable cv_;
  std::deque<ImuData_T> que_;

  // 诊断计数
  uint64_t dropped_frames_ = 0;        // 软件队列 drop-oldest 计数
  uint64_t hw_fifo_full_events_ = 0;   // INT_STATUS FIFO_FULL 事件数
  uint64_t i2c_error_count_ = 0;       // read() 失败计数
  uint64_t i2c_error_logged_ = 0;      // 已打印的失败次数（节流）
  int64_t first_fail_steady_ns_ = 0;   // 连续失败起点（>2s 判设备丢失）

  static constexpr std::size_t kMaxQueueSize = 10;      // ≈320ms@200Hz，同 event
  static constexpr int kReadTimeoutMs = 100;            // read_data 有界等待
  static constexpr int kPollIdleUs = 1000;              // 1ms 轮询节拍（usleep 参数）
  static constexpr std::size_t kFifoReadCap = 128;      // 硬件 FIFO 深度（同 SDK）
  static constexpr int64_t kI2cFailLatchNs = 2000000000LL;  // 连续失败锁存阈值
};

}  // namespace imu_sensor

#endif  // HOBOT_IMU_I2C_FIFO_DEVICE_HPP_

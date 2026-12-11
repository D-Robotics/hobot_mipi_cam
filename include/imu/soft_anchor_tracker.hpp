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

#ifndef HOBOT_IMU_SOFT_ANCHOR_TRACKER_HPP_
#define HOBOT_IMU_SOFT_ANCHOR_TRACKER_HPP_

#include <cstddef>
#include <cstdint>
#include <mutex>

#include "base/tracker/tracker.hpp"   // vendored dsc::base::TimestampTracker / PIDController

namespace imu_sensor
{

/**
 * @brief RDK-Stereo-Camera-SDK TimestampTracker 的包装：增加无 FSYNC
 *        硬件（LPWM 未启动）时的"采集时刻"时间戳模式。
 *
 * 两种模式自动切换（FIFO 中出现 FSYNC 包即升级）：
 *
 * - 采集时刻模式（默认，LPWM 未启动）：
 *   时间戳 = FIFO 读取完成时刻（CLOCK_REALTIME，与 event 路径 ev.time
 *   同域）。批内第 i 个样本（从旧到新）ts = t_read − (n−1−i)×period——
 *   最新样本取读取时刻，更早样本按采样周期回推重建。采样周期经 P 控制器
 *   （kp=0.2，同 SDK）向实测值收敛：本批 n 个样本产生于上批读取与本批
 *   读取之间，measured = Δt_read / n（宿主机时钟，鲁棒于轮询调度抖动）。
 *   不依赖相机帧——无图像流时 IMU 照常出数。
 *
 * - FSYNC 全锁相模式（LPWM 已启动且接到 IMU FSYNC 引脚）：
 *   vendored dsc::base::TimestampTracker 原样使用，master 为相机帧
 *   时间戳（update_master_timestamp_ns，采集层钩子喂入），逐包
 *   get_slave_timestamp 换算，含 SDK 的相位折叠/周期 PI 逻辑。
 *
 * @note 除零陷阱：vendored 首个 FSYNC 分支按 sample_count 求平均周期，
 *       依赖 SDK 启动握手保证计数 ≥1。本包装在采集时刻模式不向 inner
 *       转发 master 时间戳，首个 FSYNC 包在 inner 的 master 门之后被
 *       丢弃（已计数）——精确复现 SDK"首个 FSYNC 早于首个 master
 *       时间戳"的次序，使除法恒安全。
 *
 * 线程模型：update_master_timestamp_ns（采集线程）、note_read_batch 与
 * get_slave_timestamp（IMU 轮询线程）由内部互斥串行化。
 */
class SoftAnchorTracker {
 public:
  struct Config {
    /// VIN 帧周期 ns，(1000000U/vin_fps)*1000U 整µs 截断（FSYNC 模式相位折叠用）
    uint32_t master_cycle_ns = 0;
    /// 标称 IMU 采样周期 ns（1e9/odr），采集时刻模式的周期初值与钳位中心
    uint64_t nominal_period_ns = 0;
    /// 周期环 P 增益（同 SDK tracker 的 0.2）
    double kp = 0.2;
    /// 实测周期偏离当前周期超过该比例视为离群（调度抖动/丢包场景），跳过更新
    double outlier_ratio = 0.25;
    /// 周期钳位范围：nominal × (1±clamp_ratio)
    double clamp_ratio = 0.20;
  };

  explicit SoftAnchorTracker(const Config &cfg);

  /**
   * @brief FSYNC 模式：采集线程每帧喂 master（相机帧）时间戳。
   *        采集时刻模式下为 no-op（时间戳不依赖相机帧）。
   * @return 恒为 false（保留 bool 签名以兼容调用方的重锚清队列流程）。
   */
  bool update_master_timestamp_ns(uint64_t ts);

  /**
   * @brief 逐包时间戳（FSYNC 模式主路径；采集时刻模式下仅 FSYNC 包调用
   *        以触发模式升级，普通包由调用方按批内索引计算）。
   * @param is_fsync 该包是否带 FSYNC 标记；仅此时 @p trig_fsync_dt_ns 有效
   * @param trig_fsync_dt_ns FSYNC 沿到采样的偏移（ns），仅 is_fsync 时解引用
   * @return 绝对时间戳；0 表示该包尚无时间基准（FSYNC 模式握手期），调用方丢弃
   */
  uint64_t get_slave_timestamp(bool is_fsync, uint64_t *trig_fsync_dt_ns);

  /**
   * @brief 采集时刻模式：poll 线程每批 FIFO 读取完成后调用。
   *
   * 以读取时刻为锚更新采样周期：本批 n 个样本产生于上一批读取时刻与本批
   * 读取时刻之间，measured = Δt_read / n，经 P 控制器收敛（离群跳过）。
   *
   * @param t_read_ns 本批 FIFO 读取完成时刻（CLOCK_REALTIME，ns）
   * @param n 本批包数（≥1）
   * @return 当前采样周期（ns）。批内第 i 个（从旧到新）样本时间戳 =
   *         t_read_ns − (n−1−i) × 返回值。
   */
  uint64_t note_read_batch(uint64_t t_read_ns, std::size_t n);

  /// 当前是否运行在 FSYNC 全锁相模式（否则采集时刻模式）
  bool fsync_mode() const;

 private:
  mutable std::mutex mtx_;
  dsc::base::TimestampTracker inner_;   // vendored，FSYNC 锁相路径
  dsc::base::PIDController pi_;         // 采集时刻模式的周期环（P-only, kp=0.2）
  const Config cfg_;

  enum class Mode { kAcquisition, kFsync };
  Mode mode_ = Mode::kAcquisition;

  // 采集时刻模式状态
  bool acq_started_ = false;      // 已见过首个非空批（周期初值+日志）
  uint64_t period_ = 0;           // 当前采样周期估计
  uint64_t t_prev_read_ = 0;      // 上一批读取时刻（周期测量区间左端）

  // 诊断（CLOCK_MONOTONIC 墙钟，仅 FSYNC 模式 master 断流告警，不进输出时间戳）
  uint64_t last_master_wall_ns_ = 0;
  uint64_t last_warn_wall_ns_ = 0;
};

}  // namespace imu_sensor

#endif  // HOBOT_IMU_SOFT_ANCHOR_TRACKER_HPP_

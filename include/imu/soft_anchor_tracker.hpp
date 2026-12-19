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
 * @brief RDK-Stereo-Camera-SDK TimestampTracker 的包装：双域时间戳
 *        （锁相域 NTP 免疫 + 输出域逐帧换算），以及无 FSYNC 硬件时的
 *        "采集时刻"时间戳模式。
 *
 * 双域设计（NTP 校时免疫）：
 * - 锁相域（lock domain）：锁相环（折叠/周期估计/外推）全程在一个不受
 *   校时影响的时钟域运行。master 喂入用采集层钩子提供的锁相域帧戳
 *   （hbn_vnode 的 info.timestamps——内核 mono 系；或 LPWM 触发沿 HW 戳，
 *   见 HobotMipiCapIml::setFrameTsHook 第二载荷）。NTP 步进/slew 都不会
 *   进入锁相环，因此无需步进检测、虚拟时间线平移与重锚（及其假阳性）。
 * - 输出域（output domain）：图像话题实际发布的帧戳域（frame_ts_type
 *   选定）。逐帧实测换算偏移 offset = out_ts − lock_ts（同一帧事件的
 *   两域戳相减），IMU 输出戳 = 锁相域戳 + offset。NTP 步进只体现为
 *   offset 的跳变（图像帧戳同帧跳变，两者天然一致）；slew 被 offset
 *   逐帧跟踪。
 *
 * 两种模式自动切换（FIFO 中出现 FSYNC 包即升级）：
 *
 * - 采集时刻模式（默认，LPWM 未启动）：
 *   锁相域时间戳 = FIFO 读取完成时刻（CLOCK_MONOTONIC）。批内第 i 个
 *   样本（从旧到新）lock_ts = t_read − (n−1−i)×period——最新样本取读取
 *   时刻，更早样本按采样周期回推重建；输出域戳 = lock_ts + offset。
 *   采样周期经 P 控制器（kp=0.2，同 SDK）向实测值收敛：本批 n 个样本
 *   产生于上批读取与本批读取之间，measured = Δt_read / n（宿主机
 *   MONOTONIC 时钟，鲁棒于轮询调度抖动）。不依赖相机帧——无图像流时
 *   IMU 照常出数。
 *
 * - FSYNC 全锁相模式（LPWM 已启动且接到 IMU FSYNC 引脚）：
 *   vendored dsc::base::TimestampTracker 原样使用，master 为锁相域帧戳
 *   （update_master_timestamp_ns，采集层钩子喂入），逐包
 *   get_slave_timestamp 换算，含 SDK 的相位折叠/周期 PI 逻辑；输出加
 *   offset 落到输出域。
 *
 * @note 校时步进语义：offset 跳变瞬间，已入队样本保留其入队时刻的纪元
 *       戳（与图像流一致——步进前打戳的帧同样保留旧纪元），两流在步进
 *       边界各有一个 ~管线延迟的混排窗口，属预期行为；反向步进会使
 *       输出戳非单调（图像流同样非单调）。无 flush、无重锚、无假阳性。
 *       采集时刻 + REALTIME 输出域另有批间 NTP 步进监测
 *       （note_rt_offset_sample）：步进响应从"下一帧"收紧为"下一批"
 *       （≈5ms@200Hz），帧断流时不再无限期失效；FSYNC 模式 offset 逐帧
 *       刷新（≤1 帧周期），sensor 输出域不受 NTP 影响无需监测。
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
    /// 输出域换算偏移初值（采集时刻模式首个 master 帧之前使用）。节点按
    /// frame_ts_type 提供：realtime 传当前 REALTIME−MONOTONIC 采样，
    /// sensor 传 0（lock==out）。首个 master 帧到达后被逐帧实测的
    /// (out−lock) 精确替换
    int64_t out_offset_seed_ns = 0;
    /// 输出域是否为 REALTIME（系统时钟）域（frame_ts_type=realtime）。
    /// 仅此域受 NTP 校时影响（sensor 域的帧戳时钟独立于系统时钟）：
    /// true 时采集时刻模式启用批间 NTP 步进监测（note_rt_offset_sample）
    bool out_domain_realtime = false;
  };

  explicit SoftAnchorTracker(const Config &cfg);

  /**
   * @brief 每帧喂 master 时间戳（采集线程调用）。
   * @param lock_ts_ns 锁相域（NTP 免疫）帧戳：内核 mono 帧戳或 LPWM 触发
   *                   沿 HW 戳；0 = 无效（本帧跳过）
   * @param out_ts_ns  输出域帧戳（图像话题将发布的戳，frame_ts_type 域）；
   *                   与 lock_ts_ns 为同一帧事件的两域测量
   * @note 采集时刻模式下锁相不依赖 master，但 offset 照常记录（采集时刻
   *       戳换算用）；FSYNC 模式下 lock_ts_ns 喂入 inner 锁相环。
   */
  void update_master_timestamp_ns(uint64_t lock_ts_ns, uint64_t out_ts_ns);

  /**
   * @brief 逐包时间戳（FSYNC 模式主路径；采集时刻模式下仅 FSYNC 包调用
   *        以触发模式升级，普通包由调用方按批内索引计算）。
   * @param is_fsync 该包是否带 FSYNC 标记；仅此时 @p trig_fsync_dt_ns 有效
   * @param trig_fsync_dt_ns FSYNC 沿到采样的偏移（ns），仅 is_fsync 时解引用
   * @return 输出域绝对时间戳；0 表示该包尚无时间基准（FSYNC 模式握手期），
   *         调用方丢弃
   */
  uint64_t get_slave_timestamp(bool is_fsync, uint64_t *trig_fsync_dt_ns);

  /**
   * @brief 采集时刻模式：poll 线程每批 FIFO 读取完成后调用。
   *
   * 以读取时刻为锚更新采样周期：本批 n 个样本产生于上一批读取时刻与本批
   * 读取时刻之间，measured = Δt_read / n，经 P 控制器收敛（离群跳过）。
   *
   * @param t_read_ns 本批 FIFO 读取完成时刻（CLOCK_MONOTONIC，锁相域，ns）
   * @param n 本批包数（≥1）
   * @return 当前采样周期（ns）。批内第 i 个（从旧到新）样本锁相域时间戳 =
   *         t_read_ns − (n−1−i) × 返回值，加 lock_to_out_offset_ns() 得输出域。
   */
  uint64_t note_read_batch(uint64_t t_read_ns, std::size_t n);

  /**
   * @brief 采集时刻模式（仅 REALTIME 输出域）：poll 线程每批喂入一次
   *        当时的 REALTIME−MONOTONIC 采样，监测 NTP 校时步进。
   *
   * 背景：out_offset 在种子阶段（首帧前）与帧断流期间得不到逐帧刷新，
   * NTP 步进（date -s / PTP / 手动校时）会使种子纪元失效——IMU 戳停在
   * 旧纪元，与系统时钟差一个步进量，直到下一帧图像到达。本接口以批
   * （≈5ms@200Hz）粒度检测步进并立即把步进量叠加到 out_offset，把
   * "直到下一帧"收紧为"直到下一批"（无帧时也不再无限期失效）。
   *
   * 检测与种子/帧实测的 offset 解耦：维护独立的 RT−MONO 基线，正常批
   * 基线跟随（吸收 slew 漂移），偏离超容差判步进——按"变化量"叠加到
   * 当前 offset（保留其种子/帧实测构成，避免基线与帧实测间的固有偏差
   * 引发来回修正）。先取 MONO 再取 RT 的采样次序保证步进落在两读之间
   * 时测得值仍为新纪元换算值，无单样本假阳性。FSYNC 模式不启用（offset
   * 逐帧刷新，间隔≤1 帧周期）；sensor 输出域不启用（NTP 不影响该域）。
   *
   * @param rt_minus_mono_ns 采样时刻的 CLOCK_REALTIME−CLOCK_MONOTONIC（ns，
   *                         调用方须先取 MONO 再取 RT，两次读数间隔 µs 级）
   */
  void note_rt_offset_sample(int64_t rt_minus_mono_ns);

  /// 当前锁相域→输出域换算偏移（ns）快照。采集时刻模式批内换算用
  /// （FSYNC 模式由 get_slave_timestamp 内部应用）
  int64_t lock_to_out_offset_ns() const;

  /// 当前是否运行在 FSYNC 全锁相模式（否则采集时刻模式）
  bool fsync_mode() const;

 private:
  /// 锁相域戳 → 输出域（+out_offset_ns_）。平移结果非正（域配错/时间线
  /// 极小）按丢弃哨兵 0 处理，防止 uint 回绕产出垃圾戳
  uint64_t toOutDomain(uint64_t lock_ns) const;

  mutable std::mutex mtx_;
  dsc::base::TimestampTracker inner_;   // vendored，FSYNC 锁相路径（锁相域）
  dsc::base::PIDController pi_;         // 采集时刻模式的周期环（P-only, kp=0.2）
  const Config cfg_;

  enum class Mode { kAcquisition, kFsync };
  Mode mode_ = Mode::kAcquisition;

  // 采集时刻模式状态
  bool acq_started_ = false;      // 已见过首个非空批（周期初值+日志）
  uint64_t period_ = 0;           // 当前采样周期估计
  uint64_t t_prev_read_ = 0;      // 上一批读取时刻（周期测量区间左端，锁相域）

  // 双域换算：输出域戳 = 锁相域戳 + out_offset_ns_。逐帧实测 out−lock；
  // 初值取 cfg_.out_offset_seed_ns，首个 master 帧后被实测值替换
  int64_t out_offset_ns_ = 0;

  // NTP 步进监测（采集时刻 + REALTIME 输出域）：RT−MONO 基线，0 = 未建立。
  // 与 out_offset_ns_ 解耦——检测判据对基线，修正按变化量叠加到 offset
  int64_t rt_baseline_ns_ = 0;

  // 诊断（CLOCK_MONOTONIC 墙钟，仅 FSYNC 模式 master 断流告警，不进输出时间戳）
  uint64_t last_master_wall_ns_ = 0;
  uint64_t last_warn_wall_ns_ = 0;
};

}  // namespace imu_sensor

#endif  // HOBOT_IMU_SOFT_ANCHOR_TRACKER_HPP_

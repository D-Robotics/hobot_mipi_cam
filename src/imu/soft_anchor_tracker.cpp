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

#include "soft_anchor_tracker.hpp"

#include <cmath>
#include <ctime>

#include "rclcpp/rclcpp.hpp"

namespace imu_sensor
{

namespace {
constexpr uint64_t kNsPerSec = 1000000000ULL;
constexpr uint64_t kMasterStarveWarnNs = 5 * kNsPerSec;   // FSYNC 模式 master 断流告警阈值
constexpr uint64_t kWarnThrottleNs = 5 * kNsPerSec;       // 告警节流
// NTP 步进判定容差（RT−MONO 基线偏离）。下限取 50ms：chrony/ntpd 默认
// 步进阈值 128ms（更小的校时走 slew 渐变），真实步进≥该量级；采样噪声
// µs 级、批间 slew 漂移 µs 级，远低于容差，无误判空间
constexpr int64_t kRtStepTolNs = 50000000LL;

uint64_t wallClockNs()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * kNsPerSec +
           static_cast<uint64_t>(ts.tv_nsec);
}
}  // namespace

SoftAnchorTracker::SoftAnchorTracker(const Config &cfg)
    : inner_(cfg.master_cycle_ns),
      pi_(cfg.kp, 0.0, 0.0),
      cfg_(cfg),
      out_offset_ns_(cfg.out_offset_seed_ns)
{
}

void SoftAnchorTracker::update_master_timestamp_ns(uint64_t lock_ts_ns,
                                                   uint64_t out_ts_ns)
{
    std::lock_guard<std::mutex> lock(mtx_);

    // 双域换算记录：同一帧事件的（输出域戳 − 锁相域戳），逐帧实测。NTP
    // 校时只改变 out_ts_ns（锁相域帧戳不受影响）——步进体现为 offset 跳变
    // （图像帧戳同帧跳变，两域天然一致），slew 被 offset 逐帧跟踪；锁相环
    // 全程不接触校时，无需步进检测/重锚（也就没有其假阳性）。offset 跳变
    // 后已入队样本保留入队时刻纪元（与图像流步进边界的帧行为一致），
    // 不 flush
    if (lock_ts_ns != 0 && out_ts_ns != 0) {
        out_offset_ns_ = 
            static_cast<int64_t>(out_ts_ns) - static_cast<int64_t>(lock_ts_ns);
    }
    if (mode_ != Mode::kFsync) {
        // 采集时刻模式：锁相不依赖 master（时间戳 = 读取时刻 + offset），只
        // 取 offset；不向 inner 转发——保持"首个 FSYNC 早于首个 master"的
        // SDK 握手次序（inner 首个 FSYNC 分支的除零防护，见 hpp 注释）
        return;
    }

    // FSYNC 模式 master 断流诊断（仅日志，不影响输出时间戳）
    const uint64_t now_wall = wallClockNs();
    if (last_master_wall_ns_ != 0 &&
        now_wall - last_master_wall_ns_ > kMasterStarveWarnNs &&
        now_wall - last_warn_wall_ns_ > kWarnThrottleNs) {
        last_warn_wall_ns_ = now_wall;
        RCLCPP_WARN(rclcpp::get_logger("soft_anchor_tracker"),
                    "no master frame for %.1f s in FSYNC mode, "
                    "slave clock free-running",
                    (now_wall - last_master_wall_ns_) / 1e9);
    }
    last_master_wall_ns_ = now_wall;

    inner_.update_master_timestamp_ns(lock_ts_ns);
    return;
}

uint64_t SoftAnchorTracker::get_slave_timestamp(bool is_fsync,
                                                uint64_t *trig_fsync_dt_ns)
{
    std::lock_guard<std::mutex> lock(mtx_);

    if (mode_ == Mode::kFsync) {
        // FSYNC 全锁相：SDK tracker 逐包换算（锁相域），0 为"该包丢弃"
        // 哨兵（握手/master 未就绪期），原样透传
        const uint64_t v = inner_.get_slave_timestamp(
            is_fsync, is_fsync ? trig_fsync_dt_ns : nullptr);
        return v == 0 ? 0 : toOutDomain(v);
    }

    if (!is_fsync) {
        // 采集时刻模式的普通包时间戳由调用方按批内索引计算
        // （lock_ts = t_read − (n−1−i)×period，加 offset 得输出域），不经此接口
        return 0;
    }

    // FSYNC 包出现 → 升级到 SDK 全锁相模式（LPWM 已启动且接到 FSYNC）。
    // 本包直接委派 inner：inner 的 master 时钟尚未有效（采集时刻模式从未
    // 向其转发过 master），该包在计数后被 master 门丢弃——精确复现 SDK
    // 启动握手"首个 FSYNC 早于首个 master 时间戳"的次序，保证 inner 首个
    // FSYNC 分支的 sample_count 平均周期除法恒安全。之后的 master 时间戳
    // 与数据包由上方 fsync 分支正常转发/委派。
    mode_ = Mode::kFsync;
    RCLCPP_INFO(rclcpp::get_logger("soft_anchor_tracker"),
                "FSYNC packets detected, upgrade to SDK phase-locked mode "
                "(master = NTP-immune frame timestamps, lock domain)");
    const uint64_t v = inner_.get_slave_timestamp(true, trig_fsync_dt_ns);
    return v == 0 ? 0 : toOutDomain(v);
}

uint64_t SoftAnchorTracker::note_read_batch(uint64_t t_read_ns, std::size_t n)
{
    std::lock_guard<std::mutex> lock(mtx_);

    if (mode_ != Mode::kAcquisition || n == 0) {
        return period_;
    }

    if (!acq_started_) {
        // 首个非空批：周期取标称值，后续按读取区间实测收敛
        acq_started_ = true;
        period_ = cfg_.nominal_period_ns;
        t_prev_read_ = t_read_ns;
        RCLCPP_INFO(rclcpp::get_logger("soft_anchor_tracker"),
                    "acquisition-timestamp mode (no FSYNC/LPWM): IMU lock-domain "
                    "stamps = host read time (CLOCK_MONOTONIC), converted to "
                    "the frame_ts_type domain per frame, nominal period %llu ns",
                    static_cast<unsigned long long>(period_));
        return period_;
    }

    // 周期 PI：本批 n 个样本产生于 (t_prev_read_, t_read] 区间
    // （FIFO 上批已排空，本批样本全部在该区间内产生，空转轮询时段无产出，
    // 测量对轮询调度抖动鲁棒）。离群（读取时钟异常/丢批）则跳过本次更新——
    // 每批都以读取时刻重新锚定，无需专门的重锚逻辑。
    const double measured =
        static_cast<double>(t_read_ns - t_prev_read_) / static_cast<double>(n);
    const double period = static_cast<double>(period_);
    if (measured > 0.0 &&
        std::fabs(measured - period) <= period * cfg_.outlier_ratio) {
        double next = period + pi_.update(measured - period, 1.0);
        const double lo =
            static_cast<double>(cfg_.nominal_period_ns) * (1.0 - cfg_.clamp_ratio);
        const double hi =
            static_cast<double>(cfg_.nominal_period_ns) * (1.0 + cfg_.clamp_ratio);
        if (next < lo) next = lo;
        if (next > hi) next = hi;
        if (next < 1.0) next = 1.0;   // 批内回推步长恒正
        period_ = static_cast<uint64_t>(next);
    }

    t_prev_read_ = t_read_ns;
    return period_;
}

void SoftAnchorTracker::note_rt_offset_sample(int64_t rt_minus_mono_ns)
{
    std::lock_guard<std::mutex> lock(mtx_);

    // 仅采集时刻模式 + REALTIME 输出域：sensor 域不受 NTP 影响，FSYNC 模
    // 式 offset 逐帧刷新（≤1 帧周期）
    if (mode_ != Mode::kAcquisition || !cfg_.out_domain_realtime) {
        return;
    }

    if (rt_baseline_ns_ == 0) {
        rt_baseline_ns_ = rt_minus_mono_ns;   // 首样本建立基线（RT−MONO 恒正，0 可作哨兵）
        return;
    }

    const int64_t dev = rt_minus_mono_ns - rt_baseline_ns_;
    if (dev > -kRtStepTolNs && dev < kRtStepTolNs) {
        rt_baseline_ns_ = rt_minus_mono_ns;   // 正常批：基线跟随（吸收 slew 漂移）
        return;
    }

    // NTP 校时步进（或休眠唤醒等 RT 跳变）：按变化量叠加到当前 offset——
    // 保留 offset 现有构成（种子/帧实测含其固有偏差），只施加步进量；
    // 本批时间戳即刻用新纪元（调用方采样后重取 offset 快照）。已入队样本
    // 保留旧纪元（与图像流步进边界行为一致，不 flush）；反向步进使输出
    // 戳非单调，图像流同样如此，属域语义
    out_offset_ns_ += dev;
    rt_baseline_ns_ = rt_minus_mono_ns;
    RCLCPP_WARN(rclcpp::get_logger("soft_anchor_tracker"),
                "NTP clock step detected (%+.3f s): acquisition-mode "
                "output-domain offset re-anchored immediately",
                static_cast<double>(dev) / 1e9);
    return;
}

int64_t SoftAnchorTracker::lock_to_out_offset_ns() const
{
    std::lock_guard<std::mutex> lock(mtx_);
    return out_offset_ns_;
}

bool SoftAnchorTracker::fsync_mode() const
{
    std::lock_guard<std::mutex> lock(mtx_);
    return mode_ == Mode::kFsync;
}

uint64_t SoftAnchorTracker::toOutDomain(uint64_t lock_ns) const
{
    // 平移非正 = 域配错或时间线极小：按丢弃哨兵 0 处理（防 uint 回绕）
    const int64_t out = static_cast<int64_t>(lock_ns) + out_offset_ns_;
    return out > 0 ? static_cast<uint64_t>(out) : 0;
}

}  // namespace imu_sensor

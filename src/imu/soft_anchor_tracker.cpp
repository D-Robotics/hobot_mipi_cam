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
      cfg_(cfg)
{
}

bool SoftAnchorTracker::update_master_timestamp_ns(uint64_t ts)
{
    std::lock_guard<std::mutex> lock(mtx_);

    if (mode_ != Mode::kFsync) {
        // 采集时刻模式：时间戳 = FIFO 读取时刻，不依赖相机帧
        return false;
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

    inner_.update_master_timestamp_ns(ts);
    return false;
}

uint64_t SoftAnchorTracker::get_slave_timestamp(bool is_fsync,
                                                uint64_t *trig_fsync_dt_ns)
{
    std::lock_guard<std::mutex> lock(mtx_);

    if (mode_ == Mode::kFsync) {
        return inner_.get_slave_timestamp(is_fsync,
                                          is_fsync ? trig_fsync_dt_ns : nullptr);
    }

    if (!is_fsync) {
        // 采集时刻模式的普通包时间戳由调用方按批内索引计算
        // （ts = t_read − (n−1−i)×period），不经此接口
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
                "(master = camera frame timestamps)");
    return inner_.get_slave_timestamp(true, trig_fsync_dt_ns);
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
                    "acquisition-timestamp mode (no FSYNC/LPWM): IMU stamps = "
                    "host read time (CLOCK_REALTIME), nominal period %llu ns",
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

bool SoftAnchorTracker::fsync_mode() const
{
    std::lock_guard<std::mutex> lock(mtx_);
    return mode_ == Mode::kFsync;
}

}  // namespace imu_sensor

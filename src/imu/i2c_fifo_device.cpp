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

#include "i2c_fifo_device.hpp"
#include "thread_priority.hpp"

#include <dirent.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace imu_sensor
{

namespace {

constexpr double kGravAccel = 9.80665;   // m/s^2，标准重力加速度
constexpr double kPi = 3.14159265358979323846;
constexpr int kAccelLsb = 32768;         // int16 满量程 LSB

uint64_t steadyClockNs()
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

// CLOCK_REALTIME 墙钟（NTP 可步进域）——NTP 步进监测采样用（须先取
// MONO 再取 RT，见 note_rt_offset_sample 的次序约定）
uint64_t realtimeClockNs()
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

// 驱动绑定守卫：/sys/bus/i2c/devices/<bus>-<addr4hex>/driver 符号链接存在即有绑定。
// dsc I2cDevice 用 I2C_SLAVE_FORCE，能从已绑定内核驱动的地址上抢占——必须先防。
// @param[out] driver_name 绑定的驱动名（仅绑定成功时写入）
bool i2cDriverBound(int bus, int addr, std::string *driver_name)
{
    char path[64];
    snprintf(path, sizeof(path), "/sys/bus/i2c/devices/%d-%04x/driver", bus, addr);

    char target[256];
    const ssize_t n = readlink(path, target, sizeof(target) - 1);
    if (n <= 0) return false;   // 无链接：未绑定（或设备不存在）
    target[n] = '\0';

    const char *base = strrchr(target, '/');
    if (driver_name != nullptr) {
        *driver_name = base != nullptr ? base + 1 : target;
    }
    return true;
}

// 残留态恢复探测：上一进程未优雅退出（如被 kill，deinit 未执行）时，ICM 会
// 卡在运行态（PWR 低噪声、FIFO 流开启）——该状态下"分离式 write→stop→read"
// 的寄存器读会返回错值（WHO_AM_I 读不到 0x47），但单写事务仍可靠。对
// "有应答但识别失败"的地址先软复位（bank0 + DEVICE_CONFIG=1，ICM 家族通用）
// 再重探一次；复位后地址指针行为恢复默认，分离式读复原。
// 仅在地址有应答（read 非 HwError）时才写复位，减小对非 IMU 器件的扰动。
bool softResetAndProbeAgain(uint8_t bus, uint8_t addr)
{
    dsc::base::I2cDevice dev(bus, addr);
    if (!dev) return false;

    uint8_t v = 0;
    if (dev.read(0x75, &v) != dsc::Status::Ok) {
        return false;   // 无应答：地址上无器件，不必复位
    }
    // 有应答（值可能因残留态读错）→ bank0 + 软复位（单写事务，残留态下可靠）
    if (dev.write(0x76, 0x00) != dsc::Status::Ok) return false;
    if (dev.write(0x11, 0x01) != dsc::Status::Ok) return false;
    usleep(1500);   // 软复位建立时间（同 SDK init 的 1.5ms）
    return true;
}

// 总线探测：枚举 /dev/i2c-N 设备节点（数字升序）。板上实际有哪些
// adapter 由设备树/驱动决定——只探测真实存在的节点，不按固定范围猜
std::vector<int> probeI2cBuses()
{
    std::vector<int> buses;
    DIR *dir = opendir("/dev");
    if (dir == nullptr) return buses;

    while (const dirent *ent = readdir(dir)) {
        const char *name = ent->d_name;
        if (strncmp(name, "i2c-", 4) != 0) continue;
        bool digits = name[4] != '\0';   // "i2c-" 裸名不带编号，排除
        for (const char *p = name + 4; *p != '\0'; ++p) {
            if (std::isdigit(static_cast<unsigned char>(*p)) == 0) {
                digits = false;
                break;
            }
        }
        if (digits) buses.push_back(atoi(name + 4));
    }
    closedir(dir);
    std::sort(buses.begin(), buses.end());
    return buses;
}

}  // namespace

i2c_fifo_device::~i2c_fifo_device()
{
    deinit();
}

void i2c_fifo_device::set_config(const I2cImuConfig &cfg)
{
    if (!initialized_) {
        cfg_ = cfg;
    }
    return;
}

int i2c_fifo_device::set_path(std::vector<DeviceInfo_T> &dev_info)
{
    // 接口桩：I2C 后端的 bus/addr 由 init 内 scanAndOpen 对具体设备探测，
    // 接受并忽略 ImuManager 传入的探测信息以维持 imu_base 契约。
    (void)dev_info;
    return 0;
}

int i2c_fifo_device::scanAndOpen()
{
    // 总线/地址不配置：对具体设备探测——枚举 /dev/i2c-N 得到实际存在的
    // 总线 × ICM 系列常见地址 {0x68, 0x69}
    const std::vector<int> buses = probeI2cBuses();
    if (buses.empty()) {
        RCLCPP_ERROR(rclcpp::get_logger("i2c_fifo_device"),
                     "no i2c adapter under /dev (i2c-dev or driver not loaded?), "
                     "cannot probe IMU");
        return -1;
    }
    std::string bus_list;
    for (int bus : buses) {
        if (!bus_list.empty()) bus_list += ",";
        bus_list += std::to_string(bus);
    }
    RCLCPP_INFO(rclcpp::get_logger("i2c_fifo_device"),
                "probing i2c buses [ %s ] x addrs 0x68/0x69 for IMU",
                bus_list.c_str());
    const std::vector<int> addrs{0x68, 0x69};

    for (int bus : buses) {
        for (int addr : addrs) {
            std::string driver_name;
            if (i2cDriverBound(bus, addr, &driver_name)) {
                RCLCPP_INFO(rclcpp::get_logger("i2c_fifo_device"),
                            "i2c-%d addr 0x%02x: kernel driver '%s' bound, skip",
                            bus, addr, driver_name.c_str());
                continue;
            }
            // 构造即探测：打开 /dev/i2c-<bus> + I2C_SLAVE_FORCE + 逐注册型号
            // 读 WHO_AM_I（ICM-42688-P 0x75==0x47 / ICM-42607-C）
            auto dev = std::make_unique<dsc::imu::Imu>(
                static_cast<uint8_t>(bus), static_cast<uint8_t>(addr));
            if (!*dev &&
                softResetAndProbeAgain(static_cast<uint8_t>(bus),
                                        static_cast<uint8_t>(addr))) {
                // 残留态（上一进程未优雅退出）导致首轮识别失败 → 已软复位，
                // 重建探测一次
                RCLCPP_INFO(rclcpp::get_logger("i2c_fifo_device"),
                            "i2c-%d addr 0x%02x: soft reset issued before "
                            "re-probe (previous session left the sensor in a "
                            "running state)",
                            bus, addr);
                dev = std::make_unique<dsc::imu::Imu>(
                    static_cast<uint8_t>(bus), static_cast<uint8_t>(addr));
            }
            if (*dev) {
                imu_ = std::move(dev);
                resolved_bus_ = bus;
                resolved_addr_ = addr;
                model_name_ = imu_->name();
                return 0;
            }
        }
    }
    RCLCPP_WARN(rclcpp::get_logger("i2c_fifo_device"),
                "no supported IMU found on probed i2c buses [ %s ], "
                "addrs 0x68/0x69",
                bus_list.c_str());
    return -1;
}

int i2c_fifo_device::configureSensor()
{
    dsc::ImuConfig ic{};
    ic.odr_hz = cfg_.odr_hz > 0 ? static_cast<uint32_t>(cfg_.odr_hz) : 200U;
    ic.accel_fsr_g = cfg_.accel_fsr_g;
    ic.gyro_fsr_dps = cfg_.gyro_fsr_dps;
    ic.bw_sel = cfg_.bw_sel;

    dsc::Status st = imu_->init(ic);
    if (st == dsc::Status::Unsupported) {
        // fsr/bw 均为固定合法值，Unsupported 只可能来自 ODR（如 ICM-42688-P
        // 仅支持 {200,500}Hz）→ 降 200 重试一次；init 校验先于总线访问，重试干净
        RCLCPP_WARN(rclcpp::get_logger("i2c_fifo_device"),
                    "odr %u Hz unsupported by model '%s', retry at 200 Hz",
                    ic.odr_hz, model_name_.c_str());
        ic.odr_hz = 200U;
        st = imu_->init(ic);
    }
    if (st != dsc::Status::Ok) {
        RCLCPP_ERROR(rclcpp::get_logger("i2c_fifo_device"),
                     "IMU init failed, status %d", static_cast<int>(st));
        return -1;
    }
    resolved_odr_hz_ = static_cast<int>(ic.odr_hz);

    // 群延迟须在 start() 之前读取：此后 I2C 被轮询线程独占（SDK 契约）。
    // Unsupported = 该型号/配置无公共延迟文档，不补偿。
    uint64_t delay_ns = 0;
    st = imu_->group_delay_ns(&delay_ns);
    if (st == dsc::Status::Ok) {
        group_delay_ns_ = delay_ns;
        RCLCPP_INFO(rclcpp::get_logger("i2c_fifo_device"),
                    "IMU group delay %llu ns (compensated at publish)",
                    static_cast<unsigned long long>(group_delay_ns_));
    } else {
        group_delay_ns_ = 0;
        RCLCPP_INFO(rclcpp::get_logger("i2c_fifo_device"),
                    "IMU group delay not documented for this config, no compensation");
    }
    return 0;
}

int i2c_fifo_device::init()
{
    if (initialized_) return 0;   // 幂等，对齐 event_device

    if (scanAndOpen() != 0) return -1;
    if (configureSensor() != 0) {
        imu_.reset();
        return -1;
    }

    accel_scale_ = static_cast<double>(cfg_.accel_fsr_g) * kGravAccel / kAccelLsb;
    gyro_scale_ = static_cast<double>(cfg_.gyro_fsr_dps) * kPi / 180.0 / kAccelLsb;

    SoftAnchorTracker::Config tc{};
    tc.master_cycle_ns = cfg_.master_cycle_ns;
    tc.nominal_period_ns =
        1000000000ULL / static_cast<uint64_t>(resolved_odr_hz_);
    tc.out_offset_seed_ns = cfg_.out_offset_seed_ns;
    tc.out_domain_realtime = cfg_.out_domain_realtime;
    tracker_ = std::make_unique<SoftAnchorTracker>(tc);

    if (imu_->start() != dsc::Status::Ok) {   // stream-to-FIFO
        RCLCPP_ERROR(rclcpp::get_logger("i2c_fifo_device"),
                     "IMU FIFO streaming start failed");
        imu_.reset();
        tracker_.reset();
        return -1;
    }

    is_running_ = true;
    latched_error_ = false;
    handshake_done_.store(false, std::memory_order_release);
    poll_thread_ =
        std::make_shared<std::thread>(&i2c_fifo_device::pollThread, this);
    initialized_ = true;

    RCLCPP_WARN(rclcpp::get_logger("i2c_fifo_device"),
                "I2C IMU '%s' on i2c-%d addr 0x%02x, odr %d Hz, "
                "nominal period %llu ns, master cycle %u ns",
                model_name_.c_str(), resolved_bus_, resolved_addr_,
                resolved_odr_hz_,
                static_cast<unsigned long long>(tc.nominal_period_ns),
                tc.master_cycle_ns);
    return 0;
}

void i2c_fifo_device::pushSample(const ImuData_T &sample)
{
    std::lock_guard<std::mutex> lock(mtx_);
    if (que_.size() >= kMaxQueueSize) {   // drop-oldest，同 event 通路
        que_.pop_front();
        dropped_frames_++;
    }
    que_.push_back(sample);
    cv_.notify_one();
    return;
}

void i2c_fifo_device::flushQueue()
{
    std::lock_guard<std::mutex> lock(mtx_);
    if (!que_.empty()) {
        RCLCPP_INFO(rclcpp::get_logger("i2c_fifo_device"),
                    "flush %zu queued samples after timeline reset",
                    que_.size());
        que_.clear();
    }
    return;
}

void i2c_fifo_device::pollThread()
{
    // 轮询线程提实时优先级（1ms 节拍对调度延迟敏感；见 thread_priority.hpp）
    apply_thread_fifo_priority(cfg_.thread_prio, "imu_i2c_poll");
    dsc::ImuHwFifo16Packet raw[kFifoReadCap];

    while (is_running_) {
        // FIFO_FULL（INT_STATUS bit1，读清）：采样已丢、时间连续性破坏 →
        // 锁存报错（对齐用户决策：立即停流，不做自动重初始化）
        if (imu_->full()) {
            hw_fifo_full_events_++;
            latched_error_ = true;
            is_running_ = false;
            RCLCPP_ERROR(rclcpp::get_logger("i2c_fifo_device"),
                         "hw FIFO full (event #%llu): samples lost, "
                         "latching error and stopping IMU stream",
                         static_cast<unsigned long long>(hw_fifo_full_events_));
            break;
        }

        std::size_t n = 0;
        const dsc::Status st = imu_->read(raw, kFifoReadCap, &n);
        if (st != dsc::Status::Ok) {
            // 瞬时失败容忍重试（SDK 原行为：usleep 后 continue）；
            // 连续失败 >2s 判设备丢失 → 锁存（full() 在 I2C 已死时也返回
            // false，检测不到，需要此兜底）
            i2c_error_count_++;
            const uint64_t now = steadyClockNs();
            if (first_fail_steady_ns_ == 0) {
                first_fail_steady_ns_ = static_cast<int64_t>(now);
            } else if (static_cast<int64_t>(now) - first_fail_steady_ns_ >
                       kI2cFailLatchNs) {
                latched_error_ = true;
                is_running_ = false;
                RCLCPP_ERROR(rclcpp::get_logger("i2c_fifo_device"),
                             "i2c read failing for >2s (%llu errors): "
                             "device lost, latching error and stopping IMU stream",
                             static_cast<unsigned long long>(i2c_error_count_));
                break;
            }
            if (i2c_error_count_ - i2c_error_logged_ >= 1000) {   // 节流
                i2c_error_logged_ = i2c_error_count_;
                RCLCPP_WARN(rclcpp::get_logger("i2c_fifo_device"),
                            "imu i2c read failed %llu times (retrying)",
                            static_cast<unsigned long long>(i2c_error_count_));
            }
            usleep(kPollIdleUs);
            continue;
        }
        first_fail_steady_ns_ = 0;

        if (n == 0) {
            usleep(kPollIdleUs);
            continue;
        }

        // SDK 启动握手（cfg.fsync_handshake，lpwm_enable=true 时置位）：
        // 等"末包带
        // FSYNC 的批"（SDK imu_thread_func 的 camera_released 判定）才放行
        // 相机。握手完成前的批（含触发放行的这批）全部丢弃——保证首个
        // FSYNC 早于首个 master（inner 首个 FSYNC 分支的 sample_count 除法
        // 防护）且 LPWM 起振前的无锚数据不进队列。握手批末包经
        // get_slave_timestamp 计入 inner（master 门丢弃，ts=0），后续批全程
        // 走 FSYNC 锁相路径，无采集时刻时间戳混入
        if (cfg_.fsync_handshake && !handshake_done_.load(std::memory_order_acquire)) {
            if (raw[n - 1].is_fsync) {
                handshake_done_.store(true, std::memory_order_release);
                uint64_t delta_ns =
                    static_cast<uint64_t>(raw[n - 1].delta_time_us) * 1000ULL;
                (void)tracker_->get_slave_timestamp(true, &delta_ns);
                RCLCPP_WARN(rclcpp::get_logger("i2c_fifo_device"),
                            "FSYNC handshake done (fsync-marked batch tail), "
                            "releasing camera start");
                if (handshake_done_cb_) {
                    handshake_done_cb_();
                }
            }
            usleep(kPollIdleUs);
            continue;
        }

        // 采集时刻模式：本批读取完成时刻（CLOCK_MONOTONIC，锁相域）为时间
        // 戳锚（最新样本=读取时刻，更早样本批内按周期回推）；周期由
        // tracker 按读取区间实测收敛。FSYNC 模式（LPWM 已启动）逐包走
        // tracker 的 SDK 锁相路径。输出域换算偏移按批取一次快照（批内
        // 帧粒度一致）；REALTIME 输出域时批间顺带监测 NTP 步进
        const uint64_t t_read_ns = steadyClockNs();
        const bool fsync_before = tracker_->fsync_mode();
        uint64_t acq_period_ns = 0;
        int64_t acq_out_offset_ns = 0;
        if (!fsync_before) {
            acq_period_ns = tracker_->note_read_batch(t_read_ns, n);
            if (cfg_.out_domain_realtime) {
                // 先取 MONO 再取 RT：若步进恰落在两读之间，测得值仍是新纪
                // 元换算值（RT 在后读到的是步进后时钟），无单样本假阳性
                const int64_t rt_minus_mono =
                    static_cast<int64_t>(realtimeClockNs()) -
                    static_cast<int64_t>(steadyClockNs());
                tracker_->note_rt_offset_sample(rt_minus_mono);
            }
            acq_out_offset_ns = tracker_->lock_to_out_offset_ns();
        }

        for (std::size_t i = 0; i < n; ++i) {
            const dsc::ImuHwFifo16Packet &p = raw[i];

            uint64_t ts = 0;
            if (tracker_->fsync_mode()) {
                // FSYNC 全锁相：SDK tracker 逐包换算
                uint64_t delta_ns =
                    static_cast<uint64_t>(p.delta_time_us) * 1000ULL;
                ts = tracker_->get_slave_timestamp(
                    p.is_fsync, p.is_fsync ? &delta_ns : nullptr);
                if (ts == 0) continue;   // 握手/master 未就绪期丢弃
            } else if (p.is_fsync) {
                // 采集时刻模式下出现 FSYNC 包（LPWM 已启动且接到 IMU FSYNC）
                // → 触发升级到 SDK 全锁相模式。该包经 get_slave_timestamp
                // 计入 inner 后被 master 门丢弃（ts=0，master 尚未有效）；
                // 批内后续包走上面的锁相分支，升级前已入队的采集时刻样本
                // 由批尾 flushQueue 清空（两套时间线不混排）
                uint64_t delta_ns =
                    static_cast<uint64_t>(p.delta_time_us) * 1000ULL;
                ts = tracker_->get_slave_timestamp(true, &delta_ns);
                if (ts == 0) continue;
            } else {
                // LPWM 未启动（无 FSYNC）：采集时刻时间戳。锁相域回推后加
                // 输出域偏移；int64 运算防 uint 回绕，非正按丢弃哨兵处理
                const int64_t ts_i =
                    static_cast<int64_t>(t_read_ns) -
                    static_cast<int64_t>((n - 1 - i) * acq_period_ns) +
                    acq_out_offset_ns;
                if (ts_i > 0) {
                    ts = static_cast<uint64_t>(ts_i);
                }
            }
            if (ts == 0) continue;              // 丢弃哨兵（含域换算异常）
            if (ts <= group_delay_ns_) continue;   // SDK 同款守卫

            ImuData_T d{};
            d.ax = static_cast<float>(p.accel[0] * accel_scale_);
            d.ay = static_cast<float>(p.accel[1] * accel_scale_);
            d.az = static_cast<float>(p.accel[2] * accel_scale_);
            d.gx = static_cast<float>(p.gyro[0] * gyro_scale_);
            d.gy = static_cast<float>(p.gyro[1] * gyro_scale_);
            d.gz = static_cast<float>(p.gyro[2] * gyro_scale_);
            d.mx = d.my = d.mz = 0.0f;   // ImuData_T 契约：无磁力计填 0
            d.timestamp = ts - group_delay_ns_;   // 补偿到物理发生时刻
            d.status = 0;
            pushSample(d);
        }
        // 采集时刻→FSYNC 升级切换：清空软件队列，两套时间线不混排
        if (!fsync_before && tracker_->fsync_mode()) {
            flushQueue();
        }
    }
    return;
}

int i2c_fifo_device::read_data(ImuData_T *imu_data)
{
    if (imu_data == nullptr) return -1;

    std::unique_lock<std::mutex> lock(mtx_);
    if (que_.empty()) {
        if (cv_.wait_for(lock, std::chrono::milliseconds(kReadTimeoutMs)) ==
                std::cv_status::timeout ||
            que_.empty()) {
            return -1;   // 超时不触碰输出（契约同 event_device）
        }
    }
    *imu_data = que_.front();
    que_.pop_front();
    return 0;
}

void i2c_fifo_device::update_master_timestamp_ns(uint64_t lock_ts,
                                                 uint64_t out_ts)
{
    if (!tracker_) return;
    // 双域喂入：锁相环只吃 lock_ts（NTP 免疫），offset 逐帧实测换算到
    // 输出域。NTP 步进只改变 offset，不触碰锁相环，无需（也不会）触发
    // flush——已入队样本保留入队时刻纪元，与图像流步进边界的帧行为一致
    tracker_->update_master_timestamp_ns(lock_ts, out_ts);
    return;
}

int i2c_fifo_device::deinit()
{
    if (!initialized_ && poll_thread_ == nullptr) return 0;   // 幂等

    is_running_ = false;
    if (poll_thread_ != nullptr && poll_thread_->joinable()) {
        poll_thread_->join();
    }
    poll_thread_.reset();

    if (imu_ != nullptr) {
        imu_->stop();   // FIFO 回 bypass；~Imu 内 deinit 断电并关闭 fd
        imu_.reset();
    }
    {
        std::lock_guard<std::mutex> lock(mtx_);
        que_.clear();
    }
    tracker_.reset();
    initialized_ = false;

    RCLCPP_INFO(rclcpp::get_logger("i2c_fifo_device"),
                "deinit: queued-drop %llu, hw-fifo-full %llu, i2c-error %llu",
                static_cast<unsigned long long>(dropped_frames_),
                static_cast<unsigned long long>(hw_fifo_full_events_),
                static_cast<unsigned long long>(i2c_error_count_));
    return 0;
}

}  // namespace imu_sensor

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

// icm42688 input event 读取实现（协议与驱动怪癖见 event_device.hpp 头注释）。
// 架构参考 hobot_imu_sensor 的 event 方式（poll + 独立线程 + deque +
// condition_variable），并修正其已知缺陷：
//   1. 设备自动探测（EVIOCGNAME 匹配），不写死 eventX
//   2. init 失败返回错误码，绝不 exit()（会杀掉整个相机节点进程）
//   3. readn 短读/EOF 时复位帧解析状态（不复位会导致后续帧错位）
//   4. read_data 有界阻塞 wait_for，保证节点线程退出路径不死锁
//   5. 队列加上限 + 溢出丢最旧

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <ctype.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <sys/types.h>
#include <poll.h>
#include <stdint.h>
#include <math.h>
#include <algorithm>
#include <vector>
#include <string>
#include <utility>

#include <linux/input.h>
#include <linux/input-event-codes.h>

#include "event_device.hpp"
#include "thread_priority.hpp"

namespace imu_sensor
{

static const char *kInputDevDir = "/dev/input";

// ========== 事件协议的传感器族配置（新增传感器只需在此加一行） ==========
// 同款 input event 协议（9 事件帧，见 hpp 头注释）的 InvenSense ICM 系列：
//   name       芯片名：input 事件设备名为 "<name>-sensor"（如 "icm42688-sensor"，
//              S100 实测），用精确后缀匹配而非子串，避免设备名仅含族名片段时误命中
//   iio_name   本族 IIO 设备名（单设备布局；split 布局为 "<iio_name>-accel" /
//              "<iio_name>-gyro"）
//   scale_is_fsr  IIO 驱动导出的 scale 文件语义：
//                false = SI（IIO 标准）：in_accel_scale m/s²/LSB、
//                        in_anglvel_scale rad/s/LSB
//                true  = 满量程：in_accel_scale 单位 g、in_anglvel_scale 单位 dps，
//                        须按 32768 LSB 满量程换算成 SI/LSB
//   def_accel_fsr_g / def_gyro_fsr_dps  scale 读不到时的兜底满量程
//   rate_attr 本族 IIO 速率属性的通道后缀：accel 写 in_accel_<rate_attr>，
//              gyro 写 in_anglvel_<rate_attr>（X5 驱动为 "rate"；标准 IIO
//              驱动通常是 "sampling_frequency"）。目标值不写在这里，
//              由 set_sample_rate 配置（默认 kDefaultSampleRateHz）
//   dev_rate_attr 本族 IIO 设备级速率属性名：accel/gyro 设备各写
//              <设备目录>/<dev_rate_attr>（做法同 icm42688.cpp 的
//              configure_device 写 sampling_frequency；S100 split 布局即
//              icm42688-{accel,gyro} 各有一个该属性）
//   rate_attr / dev_rate_attr 二选一（都为 nullptr = 本族不配置采样率，
//              沿用驱动默认，set_sample_rate 对它无效）
//   max_event_rate_hz  本族 event 上报链路实测的稳定帧率上限，取已知板中
//              的最低值（0 = 未测/未知，如 X5 icm42607）。超过它 sysfs 回读
//              仍是请求值（驱动 ODR 真设上了），但在慢的板上 event 实际
//              帧率会劣化乱跳——回读校验发现不了，只能提前 WARN（保守值，
//              快的板上是误报但不阻止）
// 须与 imu_manager.cpp 的 kImuFamilies 保持同步。
struct ImuFamilySpec {
  const char *name;
  const char *iio_name;
  bool scale_is_fsr;
  int def_accel_fsr_g;
  int def_gyro_fsr_dps;
  const char *rate_attr;
  const char *dev_rate_attr;
  int max_event_rate_hz;
};

static const ImuFamilySpec kImuFamilies[] = {
    // S100：IIO 拆成 icm42688-{accel,gyro}，scale 为 SI，默认 ±16g/±2000dps；
    // 采样率走设备级 sampling_frequency（板端实测：档位 12.5~4000Hz，不支持
    // 的值写入直接失败）。max_event_rate_hz=200 取已知板最低值：S100
    // (10.112.133.58) 写 500 实际帧率掉到 90~250Hz 乱跳；X5 (10.112.148.59，
    // 同款 inv_icm42600 驱动) 写 500 实测 ~506Hz 正常——超限 WARN 是保守值，
    // X5 上是误报但不影响功能
    {"icm42688", "icm42688", false, 16, 2000, nullptr, "sampling_frequency", 200},
    // X5：InvenSense inv-mpu-iio 驱动，单 IIO 设备 icm43600（accel/gyro 同设备），
    // scale 为满量程，默认 ±4g/±2000dps（X5 实测 2026-11-30）；驱动 probe 强制
    // 800Hz 开流，速率属性是 in_accel_rate / in_anglvel_rate；800Hz 出流
    // 正常，无已知上限
    {"icm42607", "icm42607", true, 4, 2000, "rate", nullptr, 0},
    // {"icm42708", ...},  // 后续扩展：驱动就绪后放开即可
};

// 按设备名族匹配（kImuFamilies），返回命中的芯片名。
static std::string matchImuFamily(const std::string &name) {
  for (const auto &f : kImuFamilies) {
    if (name == std::string(f.name) + "-sensor") {
      return f.name;
    }
  }
  return "";
}

// 按芯片名查族配置（imu_dev_ 由 matchImuFamily 命中后写入，正常必在表内）。
static const ImuFamilySpec *findImuFamily(const std::string &imu_dev) {
  for (const auto &f : kImuFamilies) {
    if (imu_dev == f.name) {
      return &f;
    }
  }
  return nullptr;
}

// ========== 物理量换算（IIO scale，与 icm42688.cpp 统一口径） ==========
// event 帧 raw 与 IIO sysfs raw 同源（同一驱动、同一 mount-matrix、同一
// 满量程配置，S100 实测两条通路重力方向一致），换算直接用 IIO 驱动导出的
// scale 相乘（与 IIO buffer 通路 sample.*_x * *_scale_ 同款），结果统一为：
//   accel  m/s²/LSB
//   gyro   rad/s/LSB（单位已含在 scale 里，无需再乘 π/180）
// scale 在 init 时从 /sys/bus/iio/devices 本族设备读取（readIioScales）。
// 各族驱动的 scale 文件语义不同（见 kImuFamilies.scale_is_fsr）：SI 语义直接用；
// 满量程语义（icm42607：in_accel_scale 单位 g、in_anglvel_scale 单位 dps）
// 按 16 位输出 32768 LSB 满量程换算。读不到 scale 用本族默认满量程兜底。

// 16 位输出满量程（±FSR）对应的 LSB 数
static constexpr double kFullScaleLsb = 32768.0;
// 每 1 g 满量程的加速度 scale（m/s²/LSB）
static constexpr double kAccelSensPerG = 9.80665 / kFullScaleLsb;
// 每 1 dps 满量程的角速度 scale（rad/s/LSB）
static constexpr double kGyroSensPerDps = (3.14159265358979323846 / 180.0) / kFullScaleLsb;

static bool readDoubleFromFile(const std::string &path, double &out) {
  FILE *fp = fopen(path.c_str(), "r");
  if (!fp) {
    return false;
  }
  float f = 0.0f;
  bool ok = fscanf(fp, "%f", &f) == 1;
  fclose(fp);
  if (ok) {
    out = static_cast<double>(f);
  }
  return ok;
}

// 从 /sys/bus/iio/devices 扫描本传感器族的 IIO 设备读 scale：
//   "<iio_name>-accel" / "<iio_name>"（单设备布局）→ in_accel_scale
//   "<iio_name>-gyro"  / "<iio_name>"（单设备布局）→ in_anglvel_scale
// 成功读取则覆盖兜底值；一条都读不到只告警不失败（换算仍可用兜底值）。
int event_device::readIioScales() {
  const char *kIioDir = "/sys/bus/iio/devices";
  // 本族 IIO 设备名与 scale 语义（未知族不会出现，兜底按 icm42688 口径）
  const ImuFamilySpec *spec = findImuFamily(imu_dev_);
  const std::string iio_dev = spec ? spec->iio_name : imu_dev_;
  const bool scale_is_fsr = spec && spec->scale_is_fsr;
  const double def_accel_fsr_g = spec ? spec->def_accel_fsr_g : 16.0;
  const double def_gyro_fsr_dps = spec ? spec->def_gyro_fsr_dps : 2000.0;
  // 兜底值：本族默认满量程换算成 SI/LSB（下方从 IIO 读到则覆盖）
  accel_scale_ = def_accel_fsr_g * kAccelSensPerG;
  gyro_scale_ = def_gyro_fsr_dps * kGyroSensPerDps;
  DIR *dp = opendir(kIioDir);
  if (!dp) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "opendir %s: %s, use default scales",
                kIioDir, strerror(errno));
    return -1;
  }
  bool got_accel = false;
  bool got_gyro = false;
  struct dirent *ent;
  while ((ent = readdir(dp)) != nullptr) {
    if (strstr(ent->d_name, "iio:device") == nullptr) {
      continue;
    }
    const std::string base = std::string(kIioDir) + "/" + ent->d_name;
    char name[64] = {0};
    FILE *fp = fopen((base + "/name").c_str(), "r");
    if (!fp) {
      continue;
    }
    if (fgets(name, sizeof(name), fp)) {
      name[strcspn(name, "\n")] = '\0';
    }
    fclose(fp);
    const std::string dev_name(name);
    if (dev_name.rfind(iio_dev, 0) != 0) {
      continue;    // 非本族 IIO 设备
    }
    double val = 0.0;    // IIO 驱动的 scale 原值（语义见 scale_is_fsr）
    if (!got_accel &&
        (dev_name == iio_dev || dev_name == iio_dev + "-accel")) {
      got_accel = readDoubleFromFile(base + "/in_accel_scale", val);
      if (got_accel) {
        accel_scale_ = scale_is_fsr ? val * kAccelSensPerG : val;
      }
    }
    if (!got_gyro &&
        (dev_name == iio_dev || dev_name == iio_dev + "-gyro")) {
      got_gyro = readDoubleFromFile(base + "/in_anglvel_scale", val);
      if (got_gyro) {
        gyro_scale_ = scale_is_fsr ? val * kGyroSensPerDps : val;
      }
    }
  }
  closedir(dp);
  RCLCPP_INFO(rclcpp::get_logger("event_device"),
              "scales: accel=%.9f m/s²/LSB, gyro=%.9f rad/s/LSB "
              "(iio: accel=%s, gyro=%s)",
              accel_scale_, gyro_scale_,
              got_accel ? "read" : "default", got_gyro ? "read" : "default");
  return 0;
}

// ========== 采样率（ODR）的 sysfs 读写 ==========
// 事件帧率由 IIO 驱动的速率属性决定（属性名见 kImuFamilies.rate_attr；X5 为
// in_accel_rate / in_anglvel_rate，单位 Hz，驱动打印形如 "800.000"）。驱动的
// store 在 write() 内同步完成"停流 → 重配 → 开流"（约 10ms/次），目标值等于
// 当前值时直接返回不重配；但 store 不把重配错误返回用户态，所以写后必须回读确认。
// X5 实测 2026-12-01：800 → 200 后帧周期 1255us → 5008us，事件流在切换处最多
// 断一个周期，首帧数据有效，dmesg 无报错。
// 注意：这是板级全局设置（同板其它 IMU 消费者一并受影响），deinit 时恢复原值。

// 读 IIO 速率属性 → 毫赫兹（用整数比较和恢复，12.5Hz 这类小数速率不丢精度）
static bool readRateMilliHz(const std::string &path, int &out_mhz) {
  double val = 0.0;
  if (!readDoubleFromFile(path, val)) {
    return false;
  }
  out_mhz = static_cast<int>(val * 1000.0 + 0.5);
  return true;
}

// 写 IIO 速率属性（毫赫兹）。整数值写成 "200"，带小数的写成 "12.500"，
// 两种写法驱动的 iio_str_to_fixpoint 都接受。
static bool writeRateMilliHz(const std::string &path, int mhz) {
  FILE *fp = fopen(path.c_str(), "w");
  if (!fp) {
    return false;
  }
  bool ok = (mhz % 1000 == 0)
                ? fprintf(fp, "%d", mhz / 1000) > 0
                : fprintf(fp, "%d.%03d", mhz / 1000, mhz % 1000) > 0;
  if (fflush(fp) != 0) {    // 驱动的重配发生在 write()，这里才能拿到它的返回值
    ok = false;
  }
  if (fclose(fp) != 0) {
    ok = false;
  }
  return ok;
}

// 扫 /sys/bus/iio/devices 找本族 IIO 设备目录（匹配规则同 readIioScales）：
//   "<iio_name>"（单设备布局）→ accel / gyro 同一个目录
//   "<iio_name>-accel" / "<iio_name>-gyro"（split 布局）→ 各自目录
// 没找到的保持为空串。
static void findIioDeviceDirs(const std::string &iio_dev, std::string &accel_dir,
                              std::string &gyro_dir) {
  accel_dir.clear();
  gyro_dir.clear();
  DIR *dp = opendir("/sys/bus/iio/devices");
  if (!dp) {
    return;
  }
  struct dirent *ent;
  while ((ent = readdir(dp)) != nullptr) {
    if (strstr(ent->d_name, "iio:device") == nullptr) {
      continue;
    }
    const std::string base = std::string("/sys/bus/iio/devices") + "/" + ent->d_name;
    char name[64] = {0};
    FILE *fp = fopen((base + "/name").c_str(), "r");
    if (!fp) {
      continue;
    }
    if (fgets(name, sizeof(name), fp)) {
      name[strcspn(name, "\n")] = '\0';
    }
    fclose(fp);
    const std::string dev_name(name);
    if (dev_name.rfind(iio_dev, 0) != 0) {
      continue;    // 非本族 IIO 设备
    }
    if (dev_name == iio_dev || dev_name == iio_dev + "-accel") {
      accel_dir = base;
    }
    if (dev_name == iio_dev || dev_name == iio_dev + "-gyro") {
      gyro_dir = base;
    }
  }
  closedir(dp);
  return;
}

// 由族配置构造两路速率属性路径（accel/gyro 各一）：
//   rate_attr（通道级）：<dir>/in_accel_<rate_attr>、<dir>/in_anglvel_<rate_attr>
//   dev_rate_attr（设备级，同 icm42688.cpp 的 configure_device 写
//   sysfs_root_/sampling_frequency）：split 布局的 accel/gyro 设备目录各有一个
//   <dev_rate_attr> 属性，各写一次；单设备布局两路同路径（无此组合，不防）
// 本族未配置任何速率属性或 IIO 目录找不到 → 返回 false（路径置空）。
static bool rateAttrPaths(const ImuFamilySpec *spec, std::string &accel_path,
                          std::string &gyro_path) {
  accel_path.clear();
  gyro_path.clear();
  if (spec == nullptr ||
      (spec->rate_attr == nullptr && spec->dev_rate_attr == nullptr)) {
    return false;
  }
  std::string accel_dir, gyro_dir;
  findIioDeviceDirs(spec->iio_name, accel_dir, gyro_dir);
  if (accel_dir.empty() || gyro_dir.empty()) {
    return false;
  }
  if (spec->dev_rate_attr != nullptr) {
    accel_path = accel_dir + "/" + spec->dev_rate_attr;
    gyro_path = gyro_dir + "/" + spec->dev_rate_attr;
  } else {
    accel_path = accel_dir + "/in_accel_" + spec->rate_attr;
    gyro_path = gyro_dir + "/in_anglvel_" + spec->rate_attr;
  }
  return true;
}

// Stevens 式 EINTR-safe 完整读
static ssize_t readn(int fd, void *vptr, size_t n) {
  size_t nleft = n;
  ssize_t nread;
  char *ptr = static_cast<char*>(vptr);
  while (nleft > 0) {
    if ((nread = read(fd, ptr, nleft)) < 0) {
      if (errno == EINTR)
        nread = 0;    /* and call read() again */
      else
        return(-1);
    } else if (nread == 0)
      break;          /* EOF */
    nleft -= nread;
    ptr   += nread;
  }
  return(n - nleft);  /* return >= 0 */
}

// ========== 设备探测 ==========

static int eventDevIndex(const std::string &d_name) {
  // d_name 形如 "event12"，提取数字用于数值排序（字符串序会错排 event10 < event2）
  if (d_name.rfind("event", 0) != 0) return -1;
  int idx = 0;
  const char *p = d_name.c_str() + 5;
  if (!isdigit(static_cast<unsigned char>(*p))) return -1;
  while (*p) {
    if (!isdigit(static_cast<unsigned char>(*p))) return -1;
    idx = idx * 10 + (*p - '0');
    p++;
  }
  return idx;
}

static bool getEventDeviceName(const std::string &dev_path, std::string &name_out) {
  int fd = open(dev_path.c_str(), O_RDONLY | O_NONBLOCK);
  if (fd < 0) {
    return false;
  }
  char name[128] = {0};
  bool ok = false;
  if (ioctl(fd, EVIOCGNAME(sizeof(name) - 1), name) >= 0 && name[0] != '\0') {
    name_out = name;
    ok = true;
  }
  close(fd);
  return ok;
}

int event_device::detectEventDevice(std::string &dev_path) {
  // 1) 优先 ImuManager 传入的显式 /dev/input/eventX 路径（须为已知 IMU 设备）
  for (const auto &info : dev_info_) {
    if (info.path.rfind("/dev/input/event", 0) == 0) {
      std::string name;
      if (getEventDeviceName(info.path, name)) {
        std::string fam = matchImuFamily(name);
        if (!fam.empty()) {
          dev_path = info.path;
          imu_dev_ = fam;
          RCLCPP_INFO(rclcpp::get_logger("event_device"),
                      "use input event device %s (%s)", info.path.c_str(),
                      name.c_str());
          return 0;
        }
      }
      RCLCPP_WARN(rclcpp::get_logger("event_device"),
                  "specified device %s is not a supported imu (name: %s), "
                  "try auto detect",
                  info.path.c_str(),
                  name.empty() ? "<unreadable>" : name.c_str());
    }
  }

  // 2) 扫描 /dev/input/eventX，EVIOCGNAME 匹配设备族
  DIR *dp = opendir(kInputDevDir);
  if (!dp) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"), "opendir %s: %s",
                kInputDevDir, strerror(errno));
    return -1;
  }
  std::vector<std::pair<int, std::string>> candidates;  // (数字序, 路径)
  struct dirent *ent;
  while ((ent = readdir(dp)) != nullptr) {
    int idx = eventDevIndex(ent->d_name);
    if (idx < 0) {
      continue;
    }
    std::string p = std::string(kInputDevDir) + "/" + ent->d_name;
    std::string name;
    if (getEventDeviceName(p, name) && !matchImuFamily(name).empty()) {
      candidates.emplace_back(idx, p);
      RCLCPP_INFO(rclcpp::get_logger("event_device"),
                  "found input event device %s (%s)", p.c_str(), name.c_str());
    }
  }
  closedir(dp);

  if (candidates.empty()) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "no /dev/input/eventX device matched supported imu");
    return -1;
  }
  std::sort(candidates.begin(), candidates.end());
  if (candidates.size() > 1) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "%zu input event devices matched, use %s",
                candidates.size(), candidates.front().second.c_str());
  }
  dev_path = candidates.front().second;
  std::string name;
  if (getEventDeviceName(dev_path, name)) {
    imu_dev_ = matchImuFamily(name);
  }
  return 0;
}

// ========== imu_base 接口实现 ==========

#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <signal.h>
#include <sys/epoll.h>
#include <sys/signalfd.h>
#include <linux/input.h>
#include <stdint.h>
#include <time.h>
#include <inttypes.h>
#include <string.h>
#include <sys/ioctl.h>
static int setup_signalfd(void) {
  sigset_t mask;
  sigemptyset(&mask);
  sigaddset(&mask, SIGINT);
  sigaddset(&mask, SIGTERM);
  // 先阻塞信号：signalfd 拦截后默认处置不再生效
  if (sigprocmask(SIG_BLOCK, &mask, NULL) != 0) {
      perror("sigprocmask");
      return -1;
  }
  return signalfd(-1, &mask, SFD_NONBLOCK | SFD_CLOEXEC);
}

// ========== 采样率（ODR）配置：init 改写、deinit 恢复 ==========

// 按 sample_rate_hz_ 改写本族 IIO 设备的速率属性（做法参考 icm42688.cpp 的
// configure_device：写 sysfs 采样频率；设备级 sampling_frequency 或通道级
// 属性见 kImuFamilies 注释）。区别在于失败不阻塞 init：相机节点
// 不该因为 IMU 速率没设上而退出，沿用驱动当前速率继续出数据。
// 返回 0 = 速率已按目标值生效，或被驱动取整到它支持的档位（后者有 WARN）；
// -1 = 未配置（不支持的族 / 目标值不为正 / 读写失败，最后一种已恢复原值）。
int event_device::configure_sample_rate() {
  if (sample_rate_hz_ <= 0) {
    return -1;    // 0 = 不配置，沿用驱动默认
  }
  const ImuFamilySpec *spec = findImuFamily(imu_dev_);
  if (!spec || (spec->rate_attr == nullptr && spec->dev_rate_attr == nullptr)) {
    RCLCPP_INFO(rclcpp::get_logger("event_device"),
                "sample rate of %s is left at the driver default "
                "(no rate attribute in kImuFamilies)",
                imu_dev_.c_str());
    return -1;
  }
  std::string accel_path, gyro_path;
  if (!rateAttrPaths(spec, accel_path, gyro_path)) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "no iio device '%s' for %s, sample rate left unchanged",
                spec->iio_name, imu_dev_.c_str());
    return -1;
  }
  // 超过实测稳定上限（已知板最低值，如 S100；快的板可能实际能跑）：
  // sysfs 回读仍是请求值，慢的板上 event 实际帧率会劣化乱跳（见
  // kImuFamilies 注释），回读校验发现不了，提前 WARN
  if (spec->max_event_rate_hz > 0 && sample_rate_hz_ > spec->max_event_rate_hz) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "sample rate %d Hz exceeds the measured stable ceiling %d Hz "
                "of the %s event chain (slowest measured board), actual "
                "event rate may degrade on some boards (requesting anyway)",
                sample_rate_hz_, spec->max_event_rate_hz, imu_dev_.c_str());
  }
  const int target_mhz = sample_rate_hz_ * 1000;
  if (!readRateMilliHz(accel_path, orig_accel_rate_mhz_) ||
      !readRateMilliHz(gyro_path, orig_gyro_rate_mhz_)) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "cannot read %s / %s, sample rate left unchanged",
                accel_path.c_str(), gyro_path.c_str());
    return -1;
  }
  if (orig_accel_rate_mhz_ == target_mhz && orig_gyro_rate_mhz_ == target_mhz) {
    RCLCPP_INFO(rclcpp::get_logger("event_device"), "sample rate already %d Hz",
                sample_rate_hz_);
    return 0;
  }
  // gyro、accel 各写一次（各触发一次约 10ms 的重配），两次写连做，把两者速率
  // 不一致的窗口压到最短
  bool ok = true;
  bool wrote = false;
  if (orig_gyro_rate_mhz_ != target_mhz) {
    ok = writeRateMilliHz(gyro_path, target_mhz);
    wrote = wrote || ok;
  }
  if (ok && orig_accel_rate_mhz_ != target_mhz) {
    ok = writeRateMilliHz(accel_path, target_mhz);
    wrote = wrote || ok;
  }
  // 写后回读，以回读值为准：驱动对不支持的档位会自己取整（X5 的 inv-mpu-iio
  // 向上取整到 800/400/200/100/50/25/12/6/3 Hz 之一，见其 inv_rate_convert；
  // 例如 300 → 400，500 → 800），这里不改回原值，只把"请求值 ≠ 实际值"告警出来
  int accel_mhz = 0;
  int gyro_mhz = 0;
  const bool read_ok = readRateMilliHz(accel_path, accel_mhz) &&
                       readRateMilliHz(gyro_path, gyro_mhz);
  // 写过就在 deinit 恢复；回读成功且其实没变（取整后等于原值）则不用恢复
  sample_rate_changed_ =
      wrote && (!read_ok || accel_mhz != orig_accel_rate_mhz_ ||
                gyro_mhz != orig_gyro_rate_mhz_);
  if (!read_ok) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "Cannot read back the sample rate after setting %d Hz, "
                "restore the previous rate",
                sample_rate_hz_);
    restore_sample_rate();
    return -1;
  }
  if (!ok) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "Cannot write sample rate %d Hz (now accel %d.%03d / gyro "
                "%d.%03d Hz), restore the previous rate",
                sample_rate_hz_, accel_mhz / 1000, accel_mhz % 1000,
                gyro_mhz / 1000, gyro_mhz % 1000);
    restore_sample_rate();
    return -1;
  }
  if (accel_mhz == orig_accel_rate_mhz_ && gyro_mhz == orig_gyro_rate_mhz_) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "sample rate request %d Hz resolves to the current rate "
                "(accel %d.%03d / gyro %d.%03d Hz), nothing changed",
                sample_rate_hz_, accel_mhz / 1000, accel_mhz % 1000,
                gyro_mhz / 1000, gyro_mhz % 1000);
    return 0;
  }
  if (accel_mhz == target_mhz && gyro_mhz == target_mhz) {
    RCLCPP_INFO(rclcpp::get_logger("event_device"),
                "Set sample rate = %d Hz (was accel %d.%03d / gyro %d.%03d Hz)",
                sample_rate_hz_, orig_accel_rate_mhz_ / 1000,
                orig_accel_rate_mhz_ % 1000, orig_gyro_rate_mhz_ / 1000,
                orig_gyro_rate_mhz_ % 1000);
    return 0;
  }
  RCLCPP_WARN(rclcpp::get_logger("event_device"),
              "sample rate request %d Hz applied as accel %d.%03d / gyro "
              "%d.%03d Hz (the driver rounded it to a supported rate)",
              sample_rate_hz_, accel_mhz / 1000, accel_mhz % 1000,
              gyro_mhz / 1000, gyro_mhz % 1000);
  return 0;
}

// 恢复 configure_sample_rate 改写前的速率（只写回与原值不同的那一路）。
void event_device::restore_sample_rate() {
  if (!sample_rate_changed_) {
    return;
  }
  sample_rate_changed_ = false;
  const ImuFamilySpec *spec = findImuFamily(imu_dev_);
  std::string accel_path, gyro_path;
  if (!rateAttrPaths(spec, accel_path, gyro_path)) {
    return;
  }
  int mhz = 0;
  bool ok = true;
  if (readRateMilliHz(gyro_path, mhz) && mhz != orig_gyro_rate_mhz_) {
    ok = writeRateMilliHz(gyro_path, orig_gyro_rate_mhz_);
  }
  if (ok && readRateMilliHz(accel_path, mhz) && mhz != orig_accel_rate_mhz_) {
    ok = writeRateMilliHz(accel_path, orig_accel_rate_mhz_);
  }
  int accel_mhz = 0;
  int gyro_mhz = 0;
  const bool read_ok = readRateMilliHz(accel_path, accel_mhz) &&
                       readRateMilliHz(gyro_path, gyro_mhz);
  if (ok && read_ok && accel_mhz == orig_accel_rate_mhz_ &&
      gyro_mhz == orig_gyro_rate_mhz_) {
    RCLCPP_INFO(rclcpp::get_logger("event_device"),
                "sample rate restored to accel %d.%03d / gyro %d.%03d Hz",
                accel_mhz / 1000, accel_mhz % 1000, gyro_mhz / 1000,
                gyro_mhz % 1000);
  } else {
    RCLCPP_WARN(rclcpp::get_logger("event_device"),
                "sample rate restore may have failed (now accel %d.%03d / gyro "
                "%d.%03d Hz, expected %d.%03d / %d.%03d Hz)",
                accel_mhz / 1000, accel_mhz % 1000, gyro_mhz / 1000,
                gyro_mhz % 1000, orig_accel_rate_mhz_ / 1000,
                orig_accel_rate_mhz_ % 1000, orig_gyro_rate_mhz_ / 1000,
                orig_gyro_rate_mhz_ % 1000);
  }
  return;
}

int event_device::init() {
  if (initialized_) {
    return 0;
  }
  if (detectEventDevice(dev_path_) != 0) {
    return -1;
  }
  readIioScales();    // IIO scale 获取（失败不阻塞 init，用兜底值换算）
  // 采样率：按 set_sample_rate 的目标值改写（失败不阻塞 init，沿用驱动当前
  // 速率）。放在 open 事件设备之前：重配期间事件流会短暂中断，开流后再 open，
  // 保证读到的第一帧起就是目标速率
  configure_sample_rate();
  event_fd_ = open(dev_path_.c_str(), O_RDONLY);
  if (event_fd_ < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("event_device"), "open %s: %s",
                 dev_path_.c_str(), strerror(errno));
    restore_sample_rate();
    return -1;
  }
  // 退出信号 eventfd（pollThread 的 epoll 监听；deinit 写入触发退出）
  //exit_fd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  exit_fd_ = setup_signalfd();
  if (exit_fd_ < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("event_device"), "eventfd: %s",
                 strerror(errno));
    close(event_fd_);
    event_fd_ = -1;
    restore_sample_rate();
    return -1;
  }
  is_running_ = true;
  read_thread_ = std::make_shared<std::thread>([this] { pollThread(); });
  initialized_ = true;
  RCLCPP_INFO(rclcpp::get_logger("event_device"),
              "event device %s opened", dev_path_.c_str());
  return 0;
}

int event_device::set_path(std::vector<DeviceInfo_T> &dev_info) {
  dev_info_ = dev_info;    // 仅使用 path 以 /dev/input/event 开头的条目
  return 0;
}

// ========== 读线程（生产者，epoll 事件驱动，与 sample_imu_input.c 同款） ==========
// epoll 同时监听两个 fd：
//   event_fd_（/dev/input/eventX，EPOLLIN = 驱动上报事件）
//   exit_fd_（eventfd，deinit 写入 = 退出信号；对应 sample 里 signalfd 的角色，
//            类内不能用进程信号，eventfd 语义等价：退出事件也是普通 fd 事件）
// 无数据时 epoll_wait 阻塞（带超时上限以驱动卡死检测），零轮询 CPU。

void event_device::pollThread() {
  // 读取线程提实时优先级（配置了才生效，见 thread_priority.hpp）
  apply_thread_fifo_priority(thread_prio_, "imu_event_read");
  int index = 0, count = 0, last_count = -1;
  int16_t raw[6] = {0};
  uint64_t frame_time_us = 0;    // 帧采样时刻（帧内 ev.time 同值）
  struct input_event event;
  // sync_time 与当前系统时间差值的窗口统计（诊断日志，见组帧处）
  uint64_t sync_log_ns = 0;
  int64_t sync_min_delta_us = 0, sync_max_delta_us = 0;
  // epoll：监听 input 设备 fd + 退出 eventfd
  ep_fd_ = epoll_create1(EPOLL_CLOEXEC);
  if (ep_fd_ < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("event_device"), "epoll_create1: %s",
                 strerror(errno));
    return;
  }
  struct epoll_event epev;
  memset(&epev, 0, sizeof(epev));
  epev.events = EPOLLIN;
  epev.data.fd = event_fd_;
  bool ep_ok = epoll_ctl(ep_fd_, EPOLL_CTL_ADD, event_fd_, &epev) == 0;
  epev.data.fd = exit_fd_;
  if (ep_ok) {
    ep_ok = epoll_ctl(ep_fd_, EPOLL_CTL_ADD, exit_fd_, &epev) == 0;
  }
  if (!ep_ok) {
    RCLCPP_ERROR(rclcpp::get_logger("event_device"), "epoll_ctl: %s",
                 strerror(errno));
    close(ep_fd_);
    ep_fd_ = -1;
    return;
  }

  while (is_running_) {
    struct epoll_event events[2];
    // -1 无限阻塞最优雅，但保留 kPollTimeoutMs 上限：周期性回查
    // is_running_（退出兜底）+ 驱动卡死检测（stall_timeout_count_）
    int nready = epoll_wait(ep_fd_, events, 2, kPollTimeoutMs);
    if (nready < 0) {
      if (errno == EINTR) {
        continue;    // 被无关信号打断：回查 is_running_
      }
      RCLCPP_ERROR(rclcpp::get_logger("event_device"), "epoll_wait: %s",
                   strerror(errno));
      continue;
    }
    if (nready == 0) {
      // 连续超时超阈值 → inv_icm42688 的 input 事件上报路径卡死
      // （evdev 无事件但 IIO sysfs raw 仍活，S100 实测 2026-10-10）
      if (++stall_timeout_count_ >= kStallTimeoutCount) {
        stall_timeout_count_ = 0;
        //recoverEventChannel();
      }
      continue;    // 超时 → 回查 is_running_（退出延迟 ≤ kPollTimeoutMs）
    }
    for (int i = 0; i < nready; ++i) {
      if (events[i].data.fd == exit_fd_) {
        // deinit 的退出信号：消费掉并退出（read_data 由 cv 唤醒）
        uint64_t one;
        //read(exit_fd_, &one, sizeof(one));
        is_running_ = false;
        break;
      }
      if (!(events[i].events & EPOLLIN)) {
        continue;
      }
      stall_timeout_count_ = 0;
      recover_attempts_ = 0;    // 拿到数据 = 自愈成功，重置重试额度
      ssize_t n = read(event_fd_, &event, sizeof(event));
      if (n != static_cast<ssize_t>(sizeof(event))) {
        // 短读/EOF → 丢弃半帧并复位解析状态
        if (index != 0) {
          parse_errors_++;
          index = 0;
        }
        RCLCPP_WARN(rclcpp::get_logger("event_device"),
                    "short read %zd/%zu, reset frame state",
                    n, sizeof(event));
        continue;
      }
      if (event.type == EV_SYN) {
        if (index != 0) {    // 残帧丢弃
          parse_errors_++;
          index = 0;
        }
        continue;
      }
      if (event.type != EV_MSC) {
        continue;    // 只处理 EV_MSC（icm42688 为 MSC_RAW、icm42607 为 MSC_SCAN；
                     // 帧内只有这一种事件，故不校验 code）
      }
      // 采样时刻在 ev.time（帧内同值，µs 精度，≈DATA_THS_INT 中断时刻）
      frame_time_us = static_cast<uint64_t>(event.input_event_sec) * 1000000ull +
                      static_cast<uint64_t>(event.input_event_usec);
      // 位置协议：0-2 accel、3-5 gyro、6/7 占位、8 帧计数
      switch (index++) {
        case 0:
        case 1:
        case 2:
        case 3:
        case 4:
        case 5:
          raw[index - 1] = static_cast<int16_t>(event.value);
          break;
        case 6:
        case 7:
          break;    // 占位（icm42688 恒 0；icm42607 为 64 位中断时间戳高/低 32 位，不使用）
        case 8:
          count = static_cast<int>(event.value);
          break;
        default:
          break;    // 超出 9 个事件：异常，等 EV_SYN 复位
      }
      if (index == 9) {
        index = 0;
        if (last_count >= 0 && count != last_count + 1) {
          RCLCPP_WARN(rclcpp::get_logger("event_device"),
                      "imu frame gap: count %d -> %d (lost %d)",
                      last_count, count, count - last_count - 1);
        }
        last_count = count;
        EventFrame f;
        memcpy(f.raw, raw, sizeof(f.raw));
        f.sync_time = frame_time_us * 1000ull;    // µs → ns

        // 【诊断日志】sync_time（采样时刻）与当前系统时间的差值，节流 1s/条：
        // ev.time 时钟域是 CLOCK_REALTIME（evdev client 默认 clk_type，
        // 未经 EVIOCSCLOCKID 修改），须用同域 clock_gettime 对比；
        // delta = 采样时刻 → 用户态组帧完成时刻的延迟（DRDY 中断 → 驱动
        // 事件生成 → evdev 缓冲 → epoll 唤醒 → 线程调度）。正常应为
        // 毫秒级且平稳；cur 突增说明事件在内核侧被积压后 burst 补发。
        // 若 delta 巨大且 ≈ 系统已运行时长，说明时钟域判断有误。
        {
          struct timespec now;
          clock_gettime(CLOCK_REALTIME, &now);
          const uint64_t now_ns =
              static_cast<uint64_t>(now.tv_sec) * 1000000000ull +
              static_cast<uint64_t>(now.tv_nsec);
          const int64_t delta_us =
              static_cast<int64_t>(now_ns > f.sync_time
                                       ? (now_ns - f.sync_time) / 1000
                                       : -(f.sync_time - now_ns) / 1000);
          if (sync_log_ns == 0) {    // 首帧开窗
            sync_log_ns = now_ns;
            sync_min_delta_us = sync_max_delta_us = delta_us;
          } else {
            if (delta_us < sync_min_delta_us) sync_min_delta_us = delta_us;
            if (delta_us > sync_max_delta_us) sync_max_delta_us = delta_us;
            if (now_ns - sync_log_ns >= 1000000000ull) {    // 每秒 1 条
              RCLCPP_INFO(rclcpp::get_logger("event_device"),
                          "sync_time delta vs now: cur=%" PRId64 " us, "
                          "min=%" PRId64 " us, max=%" PRId64 " us",
                          delta_us, sync_min_delta_us, sync_max_delta_us);
              sync_log_ns = now_ns;
              sync_min_delta_us = sync_max_delta_us = delta_us;
            }
          }
        }
        pushFrame(f);
      }
    }
  }
  close(ep_fd_);
  ep_fd_ = -1;
  return;
}

// 驱动 event 通道卡死时的自愈（只做安全动作）：
//   重开 event fd 处理 evdev client 侧异常。
// 若卡死在驱动侧（evdev 无事件但 IIO sysfs raw 仍活），reopen 无法恢复，
// 此时仅报 ERROR 停止重试，由 read_data 持续超时返回、上层感知。
// 【禁止自动 rmmod/modprobe 驱动模块】——S100 实测 2026-10-10：卸载
// inv_icm42600 会触发内核崩溃导致整板重启（17:11/17:15 两次复现），
// 用户态自愈不允许承担系统级风险；确需复位驱动时由人工执行。
void event_device::recoverEventChannel() {
  if (recover_attempts_ >= kMaxRecoverAttempts) {
    if (recover_attempts_ == kMaxRecoverAttempts) {
      RCLCPP_ERROR(rclcpp::get_logger("event_device"),
                   "event channel stalled: no events for %dms, "
                   "%d reopen attempts failed. Sensor may be powered off "
                   "or inv_icm42688 input path stuck (IIO sysfs raw may "
                   "still work; manual recovery: reboot the board). "
                   "read_data will keep timing out.",
                   kStallTimeoutCount * kPollTimeoutMs,
                   kMaxRecoverAttempts);
      recover_attempts_++;    // 只报一次
    }
    return;
  }
  recover_attempts_++;
  RCLCPP_WARN(rclcpp::get_logger("event_device"),
              "no events for %dms, reopen %s (attempt %d/%d)",
              kStallTimeoutCount * kPollTimeoutMs, dev_path_.c_str(),
              recover_attempts_, kMaxRecoverAttempts);
  int new_fd = open(dev_path_.c_str(), O_RDONLY | O_NONBLOCK);
  if (new_fd < 0) {
    RCLCPP_WARN(rclcpp::get_logger("event_device"), "reopen %s: %s",
                dev_path_.c_str(), strerror(errno));
    return;
  }
  // 旧 fd 先从 epoll 摘除再 close（close 一个仍在 epoll 中的 fd 会留下
  // 悬挂的 epitem，不同内核处理不一）；新 fd 挂回 epoll 继续监听
  if (ep_fd_ >= 0 && event_fd_ >= 0) {
    epoll_ctl(ep_fd_, EPOLL_CTL_DEL, event_fd_, nullptr);
  }
  if (event_fd_ >= 0) {
    close(event_fd_);
  }
  event_fd_ = new_fd;
  if (ep_fd_ >= 0) {
    struct epoll_event epev;
    memset(&epev, 0, sizeof(epev));
    epev.events = EPOLLIN;
    epev.data.fd = event_fd_;
    epoll_ctl(ep_fd_, EPOLL_CTL_ADD, event_fd_, &epev);
  }
  return;
}

void event_device::pushFrame(const EventFrame &frame) {
  std::lock_guard<std::mutex> lk(mtx_);
  if (que_.size() >= kMaxQueueSize) {
    que_.pop_front();    // 溢出丢最旧（消费端慢于生产端时保实时性）
    dropped_frames_++;
    if (dropped_frames_ % 100 == 1) {
      RCLCPP_INFO(rclcpp::get_logger("event_device"),
                  "queue full(%zu), dropped oldest (total %llu)",
                  kMaxQueueSize, static_cast<unsigned long long>(dropped_frames_));
    }
  }
  que_.push_back(frame);
  cv_.notify_one();
  return;
}

// ========== read_data（消费者，有界阻塞） ==========

int event_device::read_data(ImuData_T *imu_data) {
  if (!initialized_ || imu_data == nullptr) {
    return -1;
  }
  std::unique_lock<std::mutex> lk(mtx_);
  // 有界阻塞（不是无界 wait）：节点析构顺序是 join 在 release_sensor 之前，
  // 若无界等待且设备停数据，节点线程将永远无法回查 is_imu_running_ → join 死锁
  bool got = cv_.wait_for(lk, std::chrono::milliseconds(kReadTimeoutMs),
                          [&] { return !que_.empty() || !is_running_; });
  if (!is_running_ || !got || que_.empty()) {
    return -1;    // deinit 唤醒 / 超时 → 错误码
  }
  const EventFrame f = que_.front();
  que_.pop_front();
  lk.unlock();

  // 物理量换算：raw × IIO scale（accel → m/s²、gyro → rad/s，scale 已含
  // 单位，无需 π/180），见文件头换算说明
  imu_data->ax = f.raw[0] * accel_scale_;
  imu_data->ay = f.raw[1] * accel_scale_;
  imu_data->az = f.raw[2] * accel_scale_;
  imu_data->gx = f.raw[3] * gyro_scale_;
  imu_data->gy = f.raw[4] * gyro_scale_;
  imu_data->gz = f.raw[5] * gyro_scale_;
  // icm42688 无磁力计
  imu_data->mx = 0.0f;
  imu_data->my = 0.0f;
  imu_data->mz = 0.0f;
  imu_data->timestamp = f.sync_time;
  imu_data->status = 0;
  return 0;
}

int event_device::deinit() {
  if (!initialized_) {
    return 0;    // 幂等
  }
  is_running_ = false;
  cv_.notify_all();    // 唤醒可能阻塞在 wait_for 的 read_data

  if (exit_fd_ >= 0) {
    // 写退出信号：pollThread 的 epoll_wait 立即返回（exit_fd 可读）→ 线程
    // 及时退出，不再依赖 kPollTimeoutMs 超时兜底
    uint64_t one = 1;
    write(exit_fd_, &one, sizeof(one));
  }

  if (read_thread_ && read_thread_->joinable()) {
    read_thread_->join();
    read_thread_ = nullptr;
  }
  // 必须关闭 fd：不关则每次 init→deinit→init 泄漏一个 evdev client
  // （内核为每个 open 分配独立事件缓冲，旧 client 继续堆事件无人读）；
  // close 走 evdev_release 正常断开驱动 client（Ctrl-C 后再启动的干净路径）
  if (event_fd_ >= 0) {
    close(event_fd_);
    event_fd_ = -1;
  }
  if (exit_fd_ >= 0) {
    close(exit_fd_);
    exit_fd_ = -1;
  }
  // 采样率是板级全局设置，退出时恢复 init 改写前的值
  restore_sample_rate();
  initialized_ = false;
  if (dropped_frames_ > 0 || parse_errors_ > 0) {
    RCLCPP_INFO(rclcpp::get_logger("event_device"),
                "deinit: dropped_frames=%llu parse_errors=%llu",
                static_cast<unsigned long long>(dropped_frames_),
                static_cast<unsigned long long>(parse_errors_));
  }
  return 0;
}

event_device::~event_device() {
  if (initialized_) {
    deinit();
  }
}

}  // namespace imu_sensor

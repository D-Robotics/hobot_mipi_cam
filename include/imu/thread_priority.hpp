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

#ifndef HOBOT_IMU_THREAD_PRIORITY_HPP_
#define HOBOT_IMU_THREAD_PRIORITY_HPP_

#include <pthread.h>
#include <sched.h>
#include <string.h>

#include <rclcpp/rclcpp.hpp>

namespace imu_sensor
{

// IMU 线程 SCHED_FIFO 优先级默认值（参数 imu_rt_prio 的兜底值）。
// 取中低档 20：高于全部普通调度（CFS）线程，保证 200Hz 采样/发布不被
// 图像处理、推理等负载挤占；低于内核 irq 线程与音频等系统级 RT 线程
// （常见 50+），不会反过来饿死系统关键路径
inline constexpr int kDefaultImuRtPrio = 20;

/**
 * @brief 给当前线程命名并（可选）切到 SCHED_FIFO 实时调度。
 *
 * 在线程函数入口调用（std::thread 无法在创建时传调度属性，只能线程内
 * 自设）。始终设置线程名（≤15 字符，ps -eLo comm / /proc/<pid>/task/
 * <tid>/comm 可见，便于排查）；prio <= 0 时到此为止，保持普通调度。
 *
 * 失败处理：无权限（非 root 且无 CAP_SYS_NICE，pthread_setschedparam 返回
 * EPERM）时打 WARN 并保持普通调度——提优先级是优化项，不构成错误，节点
 * 照常运行（行为与未合入本功能时一致）。
 *
 * @param prio SCHED_FIFO 优先级（1-99）；<= 0 只命名不提优先级
 * @param name 线程名兼日志名（如 "imu_event_read"，≤15 字符）
 */
inline void apply_thread_fifo_priority(int prio, const char *name) {
  pthread_setname_np(pthread_self(), name);
  if (prio <= 0) {
    return;
  }
  struct sched_param sp;
  memset(&sp, 0, sizeof(sp));
  sp.sched_priority = prio;
  // pthread_setschedparam 直接返回错误码（不设 errno），strerror(rc) 即可
  const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
  if (rc == 0) {
    RCLCPP_INFO(rclcpp::get_logger("imu_thread"),
                "thread '%s' -> SCHED_FIFO prio %d", name, prio);
  } else {
    RCLCPP_WARN(rclcpp::get_logger("imu_thread"),
                "SCHED_FIFO prio %d for thread '%s' failed: %s "
                "(run as root or grant CAP_SYS_NICE; keeping normal scheduling)",
                prio, name, strerror(rc));
  }
}

}  // namespace imu_sensor

#endif  // HOBOT_IMU_THREAD_PRIORITY_HPP_

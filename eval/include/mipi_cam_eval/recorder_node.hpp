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

// 评测接收端 recorder（缝2）：订阅被测 topic，按行落 CSV 元数据。
//
// 落盘布局（v2：按 topic 分文件，image/imu 不再混写）：
//   <stem>_<topic>.csv   每个 topic 一个文件；topic 名 sanitize：去前导 '/'，
//                        其余非 [A-Za-z0-9._-] 字符（含 '/'）→ '_'
//                        （如 csv_path=/out/recorder.csv、topic=/imu_data
//                          → /out/recorder_imu_data.csv）
//   <csv_path>.clock     时钟旁车（全 topic 共享一份，域归一依据，ADR-0001）
//   csv_path 参数语义 = 文件名模板：截去结尾 ".csv" 作 <stem>；
//   旧版所有 topic 混写单个 recorder.csv，分析链仍兼容可读（回退发现）。
//
// 每个 topic 文件的 CSV 列契约（与分析链 parse_recorder_csv 保持一致）：
//   topic,seq,stamp_ns,recv_mono_ns,width,height,encoding
//   - topic 列保留（单文件内冗余，但保证分文件/混写两种布局解析同构）
//   - seq：hbmem 消息为自增 index（接收丢帧检测）；其余消息为空
//   - stamp_ns：消息 header.stamp（图像默认 monotonic 域，IMU 为 REALTIME 域）
//   - recv_mono_ns：回调进入时刻 CLOCK_MONOTONIC
// 图像数据不落盘，只记元数据。
//
// 时钟旁车文件内容：
//   realtime_ns,mono_ns,offset_ns   （offset = realtime − monotonic）

#ifndef MIPI_CAM_EVAL_RECORDER_NODE_HPP_
#define MIPI_CAM_EVAL_RECORDER_NODE_HPP_

#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#ifdef EVAL_WITH_HBMEM
#include "hbm_img_msgs/msg/hbm_msg1080_p.hpp"
#endif

namespace mipi_cam_eval {

class RecorderNode : public rclcpp::Node {
 public:
  explicit RecorderNode(const rclcpp::NodeOptions &options);
  ~RecorderNode() override;

  const std::string &csv_path() const { return csv_path_; }

 private:
  // csv_file = 目标文件路径（构造期 open_topic_csv 已建好），topic 仅写列值
  void write_row(const std::string &csv_file, const std::string &topic,
                 const std::string &seq, int64_t stamp_ns, uint32_t width,
                 uint32_t height, const std::string &encoding);
  // 为 topic 打开（或复用已打开的）<stem>_<topic>.csv 并写表头；失败抛异常
  const std::string &open_topic_csv(const std::string &topic);
  // 双钟同刻采样并写旁车文件（构造时调用一次）
  void sample_and_write_clock();

  std::mutex csv_mtx_;                        // 保护 csvs_ 的写入互斥
  std::map<std::string, std::ofstream> csvs_;  // 文件路径 -> 流（按 topic 分文件）
  std::string csv_path_;
  int64_t clock_offset_ns_ = 0;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
};

}  // namespace mipi_cam_eval

#endif  // MIPI_CAM_EVAL_RECORDER_NODE_HPP_

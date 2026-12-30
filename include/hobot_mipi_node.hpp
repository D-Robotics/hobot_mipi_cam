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

#ifndef HOBOT_MIPI_NODE_HPP_
#define HOBOT_MIPI_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include "hobot_mipi_comm.hpp"
#include "hobot_mipi_cam.hpp"
#include "hobot_mipi_calibration.hpp"

// #include <vector>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

#include "sensor_msgs/msg/image.hpp"
#include <std_msgs/msg/string.hpp>
#include "hobot_mipi_fault_injector.hpp"

#include <fstream>
#include <iomanip>
#include <sys/stat.h> // mkdir

//#include "hb_mem_mgr.h"
#include "hbm_img_msgs/msg/hbm_msg1080_p.hpp"
#include "imu_manager.hpp"
#include "thread_priority.hpp"
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
namespace mipi_cam
{

class Publisher_info_base {
  public:
  // shared image message
  sensor_msgs::msg::CameraInfo::UniquePtr camera_calibration_info_ = nullptr;
  sensor_msgs::msg::CameraInfo::UniquePtr camera_calibration_info2_ = nullptr;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_ = nullptr;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub2_ = nullptr;
  std::chrono::time_point<std::chrono::system_clock> time_start_;

  // 发布帧率控制：底层VIN以max(fps, sub_fps)统一出帧，
  // 主/辅码流在发布端按各自目标帧率基于发布时刻表抽帧
  int target_fps_ = 0;            // 目标发布帧率，0表示不限制
  int64_t pub_interval_ns_ = 0;   // 目标发布周期(ns)
  int64_t next_pub_ts_ns_ = 0;    // 下一次允许发布的帧时间戳时刻(ns)
  int64_t last_pub_ts_ns_ = 0;    // 上一次已发布帧的时间戳(ns)，用于检测时间戳回退
  bool first_pub_logged_ = false; // [EVAL] startup first_pub 只打一次（每个 publisher 由自己的发布线程写）
};

class Publisher_info : public Publisher_info_base  {
  public:
  // shared image message
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_ = nullptr;
  std::string frame_id = "";
  std::string topic_type;
};

class Publisher_hbmem_info : public Publisher_info_base {
  public:
  // shared image message
  int mSendIdx;
  rclcpp::Publisher<hbm_img_msgs::msg::HbmMsg1080P>::SharedPtr publisher_hbmem_;
  std::string topic_type;
};

class MipiCamNode : public rclcpp::Node {
 public:
  MipiCamNode(const rclcpp::NodeOptions & node_options);
  ~MipiCamNode();
  void init();
  void update(std::shared_ptr<Publisher_info> pub_info);
  void hbmemUpdate(std::shared_ptr<Publisher_hbmem_info> pub_info);
  void read_imu_data();

 private:
  void save_yuv(const builtin_interfaces::msg::Time stamp, void *data, int data_size);
  void save_jpg(const builtin_interfaces::msg::Time stamp, std::string encode, int w, int h, void *data);
  void init_publisher(std::shared_ptr<Publisher_info>  Pub_info, std::string topic, std::string topic_type,
                      std::string frame_id);
  void init_publisher_hbmem(std::shared_ptr<Publisher_hbmem_info>  Pub_info, std::string topic, std::string topic_type);
  // 按topic_type(sub_前缀)为主/辅码流设置发布目标帧率
  void setPubRateLimit(Publisher_info_base *pub_info,
                       const std::string &topic_type, const std::string &topic);
  // 发布帧率抽帧：帧时间戳间隔达到pub_interval_ns_(含容差)才允许发布
  bool pubRateAllow(Publisher_info_base &pub_info, int64_t frame_ts_ns);

  // 异常模拟控制（fault injection）：激活字段集合变化时发布状态话题
  void publishFaultStatusIfChanged();
  
  void init_Calibration(Publisher_info_base*  Pub_info,
                    std::string info_topic, std::string info_file);
  void init_DualCalibration(Publisher_info_base*  Pub_info,
                    std::string info_topic, std::string info_topic2, std::string info_file);
  void init_DualCalibration(Publisher_info_base*  Pub_info, Publisher_info_base*  Pub_info2,
                    std::string info_topic, std::string info_topic2, std::string info_file);
  void init_DualCalibration_Sub(Publisher_info_base *Pub_info,
                            std::string info_topic, std::string info_topic2, std::string info_file);
  void init_DualCalibration_Sub(Publisher_info_base *Pub_info, Publisher_info_base *Pub_info2,
                            std::string info_topic, std::string info_topic2, std::string info_file);

  std::shared_ptr<MipiCam> mipiCam_ptr_;

  std::vector<std::shared_ptr<std::thread>> timer_;
  int32_t mSendIdx = 0;
  // [EVAL] startup 基准：构造函数起始的 CLOCK_MONOTONIC 纳秒
  int64_t startup_t0_ns_ = 0;

  rclcpp::TimerBase::SharedPtr timer_tmp_ = nullptr;

  std::vector<std::shared_ptr<Publisher_info>> Pub_info_;
  std::vector<std::shared_ptr<Publisher_hbmem_info>> Pub_hbmem_info_;

  sensor_msgs::msg::CameraInfo::UniquePtr camera_calibration_info_ = nullptr;
  

  // parameters
  std::string frame_id_;
  std::string io_method_name_;  // hbmem zero mem copy
  //struct NodePara nodePare_;
  std::shared_ptr<struct NodePara> nodePare_;
  int m_bIsInit;

  std::atomic_bool is_imu_running_ = false;
  std::string imu_type_;
  // IMU 采样率（Hz），参数 imu_sample_rate；0 = 沿用驱动默认（X5 为 800Hz）
  int imu_sample_rate_ = imu_sensor::event_device::kDefaultSampleRateHz;
  // IMU 线程 SCHED_FIFO 优先级（参数 imu_rt_prio，读取+发布线程共用）；
  // 0 = 保持普通调度
  int imu_rt_prio_ = imu_sensor::kDefaultImuRtPrio;
  // I2C 兜底后端总线/地址不配置：后端 init 时对具体设备探测
  // lpwm_enable=true（FSYNC 存在）时的启动握手等待：I2C 后端 IMU FIFO
  // 先开流，等"末包带 FSYNC 的批"握手后才 start 相机（init 主线程 cv
  // 等待，i2c 轮询线程回调置位）
  std::mutex imu_handshake_mtx_;
  std::condition_variable imu_handshake_cv_;
  bool imu_handshake_done_ = false;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  std::shared_ptr<imu_sensor::ImuManager> imu_manager_;
  std::vector<std::shared_ptr<std::thread>> imu_timer_;

  std::string imu_calib_file_path_; // 标定文件保存路径
  void saveImuCalibration(const std::string &file_path);

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr pub_imu_extrinsic_;

  // 异常模拟器（fault_inject 参数非空时创建；仅发布层注入，底层零改动）
  std::shared_ptr<FaultInjector> fault_injector_ = nullptr;
  // 注入状态话题：激活字段集合变化时发布（内容=逗号分隔列表，空串=全部恢复）
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_fault_status_ = nullptr;
  std::string last_fault_status_;
  // 状态发布并发保护（多个发布线程 + IMU 线程都会触发变化检测）
  std::mutex fault_status_mtx_;
  std::chrono::system_clock::time_point imu_tf_static_time_;
};
}  // namespace mipi_cam
#endif  // HOBOT_MIPI_NODE_HPP_

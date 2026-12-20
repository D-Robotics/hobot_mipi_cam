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

#ifndef HOBOT_MIPI_CAP_IML_HPP_
#define HOBOT_MIPI_CAP_IML_HPP_
#include <vector>
#include <string>
#include <map>
#include <memory>
#include <queue>
#include <thread>
#include <mutex>
#include <condition_variable>
#include "hobot_mipi_cap.hpp"
#include "hobot_mipi_comm.hpp"
#include "hb_camera_interface.h"
#include "hbn_api.h"
#include "vp_sensors.h"
#include "vse_cfg.h"
#include "gdc_cfg.h"
#include "gdc_bin_cfg.h"
#include "codec_cfg.h"
#include "GC820/nano2D.h"
#include "GC820/nano2D_util.h"
#include "opencv2/opencv.hpp"
#include "hobot_mipi_calibration.hpp"

namespace mipi_cam {

#define PIPES_TOTAL 1

typedef struct pipe_contex_s {
	hbn_vflow_handle_t vflow_fd;
	hbn_vnode_handle_t vin_node_handle;
	hbn_vnode_handle_t isp_node_handle;
	hbn_vnode_handle_t vse_node_handle;
	hbn_vnode_handle_t gdc_node_handle;
  hbn_vnode_handle_t gdc_node_handle_r;
	hbn_vnode_handle_t vpu_node_handle;
  hbn_vnode_handle_t stream_handle;
  hbn_vnode_handle_t sub_stream_handle;
	camera_handle_t cam_fd;
	vp_sensor_config_t sensor_config;
  vp_csi_config_t csi_config;
  std::shared_ptr<GdcBinBuf_ST> gdc_bin;
  std::shared_ptr<GdcBinBuf_ST> gdc_bin_r;
  int gdc_bin_buf_is_valid;
  int gdc_init_valid;
  int gdc_init_valid_r;
  int sub_stream_channel;
  bool gdc_resize_enable;
  MIPI_CAP_INFO_ST *cap_info_;
  std::shared_ptr<Opt_Awb_Config> awb_otp_data;
}pipe_contex_t;

class HobotMipiCapIml : public HobotMipiCap {
 public:
  HobotMipiCapIml() {}
  ~HobotMipiCapIml() {}

  // 初始化设备环境，如X3的sensor GPIO配置和时钟配置
  // 返回值：0，成功；-1，配置失败
  virtual int initEnv();

  // 初始化相关sensor的VIO pipeline；
  // 输入参数：info--sensor的配置参数。
  // 返回值：0，初始化成功；-1，初始化失败。
  int init(MIPI_CAP_INFO_ST &info);

  // 反初始化相关sensor的VIO pipeline ；
  // 返回值：0，反初始化成功；-1，反初始化失败。
  int deInit();

  // 启动相关sensor的VIO pipeline的码流；
  // 返回值：0，启动成功；-1，启动失败。
  int start();

  // 停止相关sensor的VIO pipeline的码流；
  // 返回值：0，停止成功；-1，停止失败。
  int stop();

  // 如果有 vps ，就 输出vps 的分层数据 channel--"single":单sensor，"left": 双目的左sensor，"right":双目的右sensor，"combine"：左右sensor拼合的图像。
  std::shared_ptr<VideoBuffer> getFrame(std::string channel);

  // camera-IMU 时间同步：主码流（双目取左目/pipe 0）每帧的帧时间戳 + LPWM
  // 触发沿钩子。须在 start() 之后注册（采集线程已在运行，内部以注册互斥保护）。
  void setFrameTsHook(
      std::function<void(uint64_t /*frame_ts_ns*/, uint64_t /*trig_ts_ns*/)> hook) override;

 protected:
  //遍历初始话的mipi host.
  void listMipiHost(std::vector<int> &mipi_hosts, std::vector<int> &started,
                    std::vector<int> &stoped);
  bool analysis_board_config();

  // 探测已经连接的sensor
  bool detectSensor(SENSOR_ID_T &sensor_info, int i2c_bus);

  int selectSensor(std::string &sensor, int &host, int &i2c_bus);

  void multiFrameTask();
  void subMultiFrameTask();
  void queueStatTask();
  void singleFrameTask();
  // pipe_idx/stream_name 仅用于 05-exposure 埋点定位（不参与取帧逻辑）
  int getVnodeFrame(hbn_vnode_handle_t handle, int channel, std::shared_ptr<VideoBuffer> buff_ptr,
                    int pipe_idx, const char *stream_name);
  void sync_awb_ae_task();

  int create_and_run_vflow(pipe_contex_t *pipe_contex);
  int creat_vse_node(pipe_contex_t *pipe_contex);
  int creat_isp_node(pipe_contex_t *pipe_contex);
  int creat_vin_node(pipe_contex_t *pipe_contex);
  int creat_gdc_node(pipe_contex_t *pipe_contex);
  int creat_gdc_node_r(pipe_contex_t *pipe_contex);
  int creat_camera_node(camera_config_t* camera_config,int64_t* cam_fd);
  int lpwm_enable_chn(pipe_contex_t *pipe_contex, uint8_t enable, uint8_t chn);
  
  int config_awb_otp(pipe_contex_t *pipe_contex); 

  bool m_inited_ = false;
  bool started_ = false;
  // 码流获取线程与 start() 的同步门：线程在 init() 创建（早于 vflow 启动），
  // multiFrameTask/subMultiFrameTask 先在门上等待，start() 完成 vflow 启动后
  // notify 放行；stop()/deInit() 置 started_=false 并 notify，等待中的线程
  // 直接退出（started_ 的写均在 vflow_start_mtx_ 内，等待谓词无竞态）
  std::mutex vflow_start_mtx_;
  std::condition_variable vflow_start_cv_;
  bool vflow_started_ = false;
  bool combine_flag_ = false;
  int vin_enable_ = true;
  int vps_enable_ = true;
  int entry_index_ = 0;
  int sensor_bus_ = 2;
  int pipeline_id_ = 0;
  char cal_tpye_ = 0; //0x00:针孔标定；0x01：鱼眼标定。
  std::string eeprom_name_ = "";
  std::vector<int> mipi_started_;
  std::vector<int> mipi_stoped_;
  std::map<int, BOARD_CONFIG_ST> board_config_m_;
  std::map<int, std::vector<std::string>> host_sensor_m_;
  std::shared_ptr<std::thread> multi_frame_task_ = nullptr;
  std::shared_ptr<std::thread> sub_multi_frame_task_ = nullptr;
  std::shared_ptr<std::thread> queue_stat_task_ = nullptr;
  std::shared_ptr<std::thread> awb_ae_sync_task_ = nullptr;
  std::vector<std::shared_ptr<GdcBinBuf_ST>> gdc_bin_buf_;
  std::vector<std::shared_ptr<Opt_Awb_Config>> awb_otp_data_;

  std::mutex queue_mtx_;

  typedef struct hbn_cfg {
    vin_attr_t vin_attr; 
    isp_cfg_t isp_attr;
    vse_cfg_t vse_attr;
    codec_cfg_t codec_attr;
  } hbn_cfg_t;

  typedef struct gdc_cfg {
    param_t gdc_param; 
    window_t  wnds;
    uint32_t wnd_num;
  } gdc_cfg_t;

  std::vector<std::shared_ptr<gdc_cfg_t>> v_gdc_cfg_;

  camera_config_t g_camera_config[PIPES_TOTAL];
  deserial_config_t g_deserial_config[PIPES_TOTAL];
  mipi_config_t g_mipi_config[PIPES_TOTAL];
  hbn_cfg_t g_hbn_cfg[PIPES_TOTAL];
  mipi_host_cfg_t g_mipi_host_cfg[PIPES_TOTAL];
  hbn_vflow_handle_t g_vflow_fd[PIPES_TOTAL] = {0};
  int64_t g_cam_fd[PIPES_TOTAL] = {-1};
  hbn_vnode_handle_t vse_node_handle[PIPES_TOTAL] = {0};

  std::vector<pipe_contex_t> pipe_contex;
  // [EVAL] startup first_frame：每 pipe/流只打一次；分别由对应采集线程写
  std::vector<bool> first_main_frame_logged_;
  std::vector<bool> first_sub_frame_logged_;

  // 主码流帧时间戳钩子（setFrameTsHook 注册；multiFrameTask 中 pipe 0/左目
  // 主码流每帧调用，载荷=输出域帧戳+锁相域帧戳（LPWM 触发沿优先，
  // 退回内核 mono，见 VideoBuffer::lock_ts_ns）。注册发生在 start() 之后、
  // 采集线程运行中，故需互斥。
  std::function<void(uint64_t, uint64_t)> frame_ts_hook_;
  std::mutex frame_ts_hook_mtx_;
};

}  // namespace mipi_cam


#endif  // HOBOT_MIPI_CAP_IML_HPP_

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
#include "opencv2/opencv.hpp"
#include <stdint.h>
#include "hobot_mipi_cap.hpp"
#include "hobot_mipi_comm.hpp"
#include "hb_camera_interface.h"
#include "hbn_vpf_interface.h"
#include "vp_sensors.h"
#include "hb_gdc_cfg.h"
#include "gdc_cfg.h"
#include "hobot_mipi_calibration.hpp"

namespace mipi_cam {

#define PIPES_TOTAL 1


typedef enum {
	PIPELINE_SCENE_ISP_BYPASS    = 0,    /** 情景0(不需要ISP): Sensor 输出 YUV数据*/
	PIPELINE_SCENE_ISP_ONLY      = 1,    /** 情景1(ISP): 不需要运行YNR的Sensor, 或者宽和高 > 2048的sensor */
	PIPELINE_SCENE_ISP_YNR       = 2,    /** 情景2(ISP + YNR): 需要运行YNR的Sensor, 并且宽和高 <= 2048的sensor */
	PIPELINE_SCENE_MAX                   /**< 枚举边界，不可用作实际参数 */
} pipeline_usage_scene_type_t;

typedef struct {
	int isp_mode;
	int isp_hw_id;
	int isp_slot_id;

	int ynr_mode;
	int ynr_slot_id;

	int pym_slot_id;
	int pym_hw_id;
	int pym_mode;

	//PIPELINE_SCENE_ISP_BYPASS
	int is_online_vin_pym;

	//PIPELINE_SCENE_ISP_ONLY
	int is_online_vin_isp;
	int is_online_isp_pym;

	//PIPELINE_SCENE_ISP_YNR
	int is_online_isp_ynr;
	int is_online_ynr_pym;
}pipeline_channel_info_t;

typedef struct pipe_contex_s {
	hbn_vflow_handle_t vflow_fd;
	hbn_vnode_handle_t vin_node_handle;
	hbn_vnode_handle_t isp_node_handle;
  hbn_vnode_handle_t ynr_node_handle;
	hbn_vnode_handle_t pym_node_handle;
	hbn_vnode_handle_t gdc_node_handle;
  hbn_vnode_handle_t gdc_node_handle_r;
	hbn_vnode_handle_t vpu_node_handle;
  hbn_vnode_handle_t stream_handle;
	camera_handle_t cam_fd;
  deserial_handle_t des_fd;
	vp_sensor_config_t sensor_config;
  vp_csi_config_t csi_config;
  std::shared_ptr<GdcBinBuf_ST> gdc_bin;
  std::shared_ptr<GdcBinBuf_ST> gdc_bin_r;
  int gdc_init_valid = 0;
  int gdc_init_valid_r = 0;
  int stream_group = 0;
  int main_stream_group_idx = 0;
  int sub_stream_group_idx = 1;
  bool sub_stream_valid = false;
  // GDC生效时的GDC后PYM节点(PYM2)：主/子码流经PYM2的group0/1分流
  hbn_vflow_handle_t vflow_post_fd = 0; //PYM2所在的独立vflow(M2M节点独立成flow,由CPU桥接sendframe喂帧,hobot_cv同款)
  hbn_vnode_handle_t pym_node_handle_post = 0; //GDC后PYM节点
  pym_cfg_t *pym_cfg_post = nullptr; //GDC后PYM的独立配置副本(输入=GDC输出,group0=主,group1=子)
  bool pym_post_valid = false; //PYM+GDC+PYM流程生效(任一GDC生效且非"stream_mode_==1仅标定")
  hbn_vnode_handle_t pym_post_src_handle = 0; //PYM2的输入源GDC节点(桥接线程getframe后sendframe喂入)
  MIPI_CAP_INFO_ST *cap_info_;
  pipeline_channel_info_t pipe_info_;
  pipeline_usage_scene_type_t sensor_type_;
  int gsml_link_port_; // 0~3
  bool camera_bind_ = true;
}pipe_contex_t;

typedef struct {
  std::string sensor_type; //must
  std::string camera_mode; //must,"single"： 每个连接输出一个sensor的数据； "dual":每个连接输出两个sensor的数据。
  int dual_mode; //must
  int link_port; //must
  int mipi_rx;//must
  int dual_seq; //option
  bool valid_phy; //option
  int phy; //option
  bool valid_port2; //option
  int link_port2; //when dual mode is must
  int mipi_rx2; //when dual mode is must
  bool valid_phy2; //option
  int phy2; //option
  std::string calibration_file;
} LINK_CONFIG_ST;

typedef struct {
  std::string deserial_name;
  std::string deserial_type; // 可选："hsmt"表示解串器由sensor驱动库自管理，vflow不创建deserial节点
  std::vector<LINK_CONFIG_ST> link;
} GSML_CONFIG_ST;

typedef struct {
  deserial_config_t deserial_attr;
  deserial_handle_t des_fd;
  std::vector<std::shared_ptr<pipe_contex_t>> pipe;
} DESERIAL_CONTEX_ST;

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
  int mipi_init(MIPI_CAP_INFO_ST &info);
  int gsml_init(MIPI_CAP_INFO_ST &info);
  int gsml_init_hsmt(const GSML_CONFIG_ST &gsml_cfg);

  // 反初始化相关sensor的VIO pipeline ；
  // 返回值：0，反初始化成功；-1，反初始化失败。
  int deInit();

  // 启动相关sensor的VIO pipeline的码流；
  // 返回值：0，启动成功；-1，启动失败。
  int start();

  // 停止相关sensor的VIO pipeline的码流；
  // 返回值：0，停止成功；-1，停止失败。
  int stop();

  std::shared_ptr<VideoBuffer> getFrame(std::string channel);

  // camera-IMU 时间同步：主码流（双目取左目/pipe 0）每帧的
  // VideoBuffer::timestamp（输出域帧戳）+ lock_ts_ns（锁相域/NTP 免疫帧戳：
  // LPWM 触发沿优先，退回内核 mono）钩子。
  // 须在 start() 之后注册（采集线程已在运行，内部以注册互斥保护）。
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
  void gdcToPymBridgeTask(int pipe_idx); //GDC输出→PYM2(M2M)的CPU桥接线程(每pipe一个)：getframe(GDC)→sendframe(PYM2)→releaseframe(零拷贝句柄传递)
  int getVnodeFrame(hbn_vnode_handle_t handle, int channel, std::shared_ptr<VideoBuffer> buff_ptr);
  int getVnodeFrameGroup(hbn_vnode_handle_t handle, int group_idx, std::shared_ptr<VideoBuffer> buff_ptr);
  int copyGroupFrameToBuffer(const hbn_vnode_image_group_t &out_img, int group_idx, std::shared_ptr<VideoBuffer> buff_ptr);
  int create_and_run_vflow(std::shared_ptr<pipe_contex_t> pipe_contex);
  int create_and_run_vflow_step1(std::shared_ptr<pipe_contex_t> pipe_contex);
  int create_and_run_vflow_step2(std::shared_ptr<pipe_contex_t> pipe_contex);
  int create_pym_node(std::shared_ptr<pipe_contex_t> pipe_contex, int hw_id, int slot_id, int pym_mode);
  int create_pym_node_post(std::shared_ptr<pipe_contex_t> pipe_contex, int hw_id, int slot_id, int pym_mode,
      int in_width, int in_height); //GDC后PYM: 输入上游GDC输出(in_width/in_height),group0主/group1子分流
  int create_gdc_pym_nodes(std::shared_ptr<pipe_contex_t> pipe_contex); //创建GDC(矫正)/GDC_r(旋转)/GDC后PYM/PYM节点
  int bind_gdc_pym_stream(std::shared_ptr<pipe_contex_t> pipe_contex); //添加GDC/PYM节点到flow并按场景绑定链路、选择应用码流
  int create_isp_node(std::shared_ptr<pipe_contex_t> pipe_contex, int hw_id, int slot_id, int mode, int is_online);
  int create_ynr_node(std::shared_ptr<pipe_contex_t> pipe_contex, int slot_id, int work_mode);
  int create_vin_node(std::shared_ptr<pipe_contex_t> pipe_contex, int is_online, int link_port);
  int create_gdc_node(std::shared_ptr<pipe_contex_t> pipe_contex);
  int create_gdc_node_r(std::shared_ptr<pipe_contex_t> pipe_contex);
  int create_deserial_node(std::shared_ptr<pipe_contex_t> pipe_contex);
  int create_deserial_node(deserial_config_t *deserial_attr, deserial_handle_t &des_fd);
  int create_camera_node(std::shared_ptr<pipe_contex_t> pipe_contex, int link_port);

  int create_gsml_gdc_bin(std::shared_ptr<pipe_contex_t> pipe_contex);
  std::vector<std::shared_ptr<GdcBinBuf_ST>> create_gsml_gdc_bin_stereo(std::shared_ptr<pipe_contex_t> pipe_contex, std::vector<sensor_msgs::msg::CameraInfo> *cam_pair);
  std::shared_ptr<GdcBinBuf_ST> create_gsml_gdc_bin_single(std::shared_ptr<pipe_contex_t> pipe_contex, sensor_msgs::msg::CameraInfo *cam_info);
  bool read_gsml_config(std::string gsml_cfg_file);

  void pipeline_connect_param_init(std::shared_ptr<pipe_contex_t> pipe_contex);
  void deserial_config_update(deserial_config_t *deserial, const camera_config_t *camera_config, int link_port);

  // -----------------------------------------------------------------------------------------------------

  bool m_inited_ = false;
  bool started_ = false;
  // 码流获取线程与 start() 的同步门（对齐 X5）：取数线程在 init() 创建
  // （早于 vflow 启动），multiFrameTask/gdcToPymBridgeTask 先在门上等待，
  // start() 完成 vflow 启动后 notify 放行；stop()/deInit() 置 started_=
  // false 并 notify，等待中的线程直接退出（started_ 的写均在
  // vflow_start_mtx_ 内，等待谓词无竞态）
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
  std::vector<int> mipi_started_;
  std::vector<int> mipi_stoped_;
  int pym_channel_ = 0;
  int vin_online_isp = 0;
  int isp_online_ynr = 1;
    std::map<int, BOARD_CONFIG_ST> board_config_m_;
  std::map<int, std::vector<std::string>> host_sensor_m_;
  std::vector<std::shared_ptr<std::thread>> task_;
  std::vector<GSML_CONFIG_ST> gsml_config_;
  int isp0_next_slot_id = 4;
  int pym_hw_used_[8] = {0}; // PYM硬件实例占用登记(S600 5个PYM0~4)：create_gdc_pym_nodes登记PYM1/PYM2的hw，init()清零
  std::vector<std::shared_ptr<GdcBinBuf_ST>> gdc_bin_buf_;
  std::vector<std::shared_ptr<GdcBinBuf_ST>> gdc_bin_buf_r_;
  std::vector<std::shared_ptr<Opt_Awb_Config>> awb_otp_data_;

  std::mutex queue_mtx_;

  typedef struct gdc_cfg {
    param_t gdc_param; 
    window_t  wnds;
    uint32_t wnd_num;
  } gdc_cfg_t;

  std::vector<std::shared_ptr<gdc_cfg_t>> v_gdc_cfg_;

  camera_config_t g_camera_config[PIPES_TOTAL];
  deserial_config_t g_deserial_config[PIPES_TOTAL];
  mipi_config_t g_mipi_config[PIPES_TOTAL];
  mipi_host_cfg_t g_mipi_host_cfg[PIPES_TOTAL];
  hbn_vflow_handle_t g_vflow_fd[PIPES_TOTAL] = {0};
  int64_t g_cam_fd[PIPES_TOTAL] = {-1};
  hbn_vnode_handle_t pym_node_handle[PIPES_TOTAL] = {0};
  std::vector<std::shared_ptr<pipe_contex_t>> pipe_contex;
  std::vector<std::shared_ptr<DESERIAL_CONTEX_ST>> deserial_contex;

  // 主码流帧时间戳钩子（setFrameTsHook 注册；multiFrameTask 中 pipe 0/左目
  // 主码流每帧调用，载荷=输出域帧戳+锁相域帧戳（见 VideoBuffer::lock_ts_ns）。
  // 注册发生在 start() 之后、
  // 采集线程运行中，故需互斥。
  std::function<void(uint64_t, uint64_t)> frame_ts_hook_;
  std::mutex frame_ts_hook_mtx_;

};

}  // namespace mipi_cam


#endif  // HOBOT_MIPI_CAP_IML_HPP_

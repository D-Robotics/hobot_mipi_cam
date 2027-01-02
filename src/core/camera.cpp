// Copyright (c) 2026 Horizon Robotics.
// SPDX-License-Identifier: Apache-2.0

#include "hobot/mipi/camera.h"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>

#include "hobot/core/buffer_pool.h"
#include "hobot/core/log.h"
#include "hobot/core/stop_token.h"

// The headers of the existing camera code are on the include path as system
// headers (see cmake/pure_build.cmake): they were not written against
// -Wall, and their warnings are not this file's to answer for.
#include "hobot_mipi_cam.hpp"
#include "hobot_mipi_comm.hpp"

namespace hobot {
namespace mipi {
namespace {

// One fixed tag for the facade (spec D4).
constexpr const char kTag[] = "mipi_camera";

// How many frames may be alive at the same time: the camera pipeline has its
// own five, these are the copies handed to the consumers.
constexpr size_t kFrameBuffers = 6;
// How long to wait for one of them when the consumers hold on to all.
constexpr int kPoolWaitMs = 200;
// The main stream of a single camera.
constexpr const char kMainChannel[] = "single";

bool IsRotationAllowed(double rotation) {
  return rotation == 0.0 || rotation == 90.0 || rotation == 180.0 ||
         rotation == 270.0;
}

// The camera of the X5 behind the facade. The pipeline, the calibration and
// the capture thread are those of the ROS node (class MipiCam); the facade
// adds what a plain program needs: frames as VideoFrame, a timeout, a stop.
class MipiCameraImpl final : public Camera {
 public:
  ~MipiCameraImpl() override { DeInit(); }

  Status Init(const CameraConfig& config) override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (cam_) {
      return Status::kOk;  // already initialized; nothing changes
    }
    if (config.channel < 0 || config.channel > 3) {
      HB_LOG_ERROR(kTag, "channel %d is out of range, 0 to 3", config.channel);
      return Status::kInvalidArgument;
    }
    // NV12 has half as many chroma rows as luma rows, so the height has to be even.
    if (config.image_width == 0 || config.image_height == 0 ||
        config.image_width % 2 != 0 || config.image_height % 2 != 0) {
      HB_LOG_ERROR(kTag, "%ux%u is not a size an NV12 frame can have",
                   config.image_width, config.image_height);
      return Status::kInvalidArgument;
    }
    if (config.framerate <= 0 || config.framerate > 120) {
      HB_LOG_ERROR(kTag, "framerate %d is out of range, 1 to 120", config.framerate);
      return Status::kInvalidArgument;
    }
    if (config.frame_ts_type != "sensor" && config.frame_ts_type != "realtime") {
      HB_LOG_ERROR(kTag, "frame_ts_type \"%s\" is neither \"sensor\" nor \"realtime\"",
                   config.frame_ts_type.c_str());
      return Status::kInvalidArgument;
    }
    if (!IsRotationAllowed(config.rotation)) {
      HB_LOG_ERROR(kTag, "rotation %g is not 0, 90, 180 or 270", config.rotation);
      return Status::kInvalidArgument;
    }

    // The parameters of the ROS node, with the node's defaults, filled from
    // the configuration. NodePara has members without a default, so every
    // one of them is set here.
    auto para = std::make_shared<mipi_cam::NodePara>();
    const char* distro = std::getenv("TROS_DISTRO");
    para->config_path_ = "/opt/tros/" + std::string(distro != nullptr ? distro : "") +
                         "/lib/mipi_cam/config/";
    para->video_device_name_ = config.video_device;
    para->channel_ = config.channel;
    para->channel2_ = 2;
    para->camera_info_url_ = "";
    para->camera_calibration_file_path_ = config.camera_calibration_file_path;
    para->out_format_name_ = "nv12";
    para->gdc_bin_file_ = config.gdc_bin_file;
    para->image_width_ = static_cast<int>(config.image_width);
    para->image_height_ = static_cast<int>(config.image_height);
    para->sub_image_width_ = 960;
    para->sub_image_height_ = 540;
    para->framerate_ = config.framerate;
    para->sub_framerate_ = 30;
    para->rotation_ = config.rotation;
    para->cal_rotation_ = 0.0;
    para->stream_mode_ = 0;
    para->device_mode_ = "single";
    para->dual_combine_ = 0;
    para->lpwm_enable_ = config.lpwm_enable;
    para->gdc_enable_ = config.gdc_enable;
    para->frame_ts_type_ = config.frame_ts_type;
    para->link_type_ = 0;
    para->link_port_ = 0;
    para->gsml_cfg_file_ = "";
    para->cal_alpha_ = 0.0;
    para->sub_stream_enable_ = false;
    para->sync_awb_ = false;
    para->sync_ccm_ = false;
    para->sync_ae_ = false;
    para->print_isp_log_ = false;

    auto cam = mipi_cam::MipiCam::create_mipicam();
    if (cam == nullptr) {
      return Status::kInternal;
    }
    // The same sequence the ROS node goes through: the environment, the
    // calibration from the module's EEPROM, the pipeline.
    if (cam->init(para) != 0) {
      HB_LOG_ERROR(kTag, "initializing the camera failed");
      return Status::kInternal;
    }
    cam_ = cam;
    para_ = para;
    config_ = config;
    return Status::kOk;
  }

  Status GetInfo(CameraInfo* info) const override {
    if (info == nullptr) {
      return Status::kInvalidArgument;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!cam_) {
      return Status::kNotInitialized;
    }
    // init() wrote back what the camera really is.
    info->image_width = para_->image_width_ > 0 ? static_cast<uint32_t>(para_->image_width_) : 0;
    info->image_height = para_->image_height_ > 0 ? static_cast<uint32_t>(para_->image_height_) : 0;
    info->sensor_type = para_->video_device_name_;
    return Status::kOk;
  }

  Status Start() override {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!cam_) {
      return Status::kNotInitialized;
    }
    if (cam_->isCapturing()) {
      return Status::kOk;
    }
    // A fresh token: the old one has stop requested, for good.
    stop_token_ = std::make_unique<StopToken>();
    if (cam_->start() != 0) {
      stop_token_.reset();
      HB_LOG_ERROR(kTag, "starting the camera failed");
      return Status::kInternal;
    }
    return Status::kOk;
  }

  Status GetFrame(hobot::VideoFrame* frame, int timeout_ms) override {
    if (frame == nullptr) {
      return Status::kInvalidArgument;
    }
    // One GetFrame() at a time, and none while Stop() is at the camera.
    std::lock_guard<std::mutex> frame_lock(frame_mutex_);
    StopToken* stop = stop_token_.get();
    if (cam_ == nullptr) {
      return Status::kNotInitialized;
    }
    if (stop == nullptr) {
      return Status::kNotInitialized;  // initialized, but Start() was not called
    }
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    for (;;) {
      if (stop->StopRequested()) {
        return Status::kStopped;
      }
      // Takes up to about one frame interval plus 100 ms when no frame comes.
      std::shared_ptr<mipi_cam::VideoBuffer> raw = cam_->getVideoBuffer(kMainChannel);
      if (raw != nullptr) {
        return CopyFrame(*raw, frame, stop);
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        return stop->StopRequested() ? Status::kStopped : Status::kTimeout;
      }
    }
  }

  Status Stop() override {
    std::lock_guard<std::mutex> frame_lock(frame_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_token_ == nullptr) {
      return Status::kOk;  // not running
    }
    // First wake whoever waits for a frame; getVideoBuffer() ends by itself.
    stop_token_->RequestStop();
    stop_token_.reset();
    if (cam_ == nullptr) {
      return Status::kNotInitialized;
    }
    if (!cam_->isCapturing()) {
      return Status::kOk;
    }
    if (cam_->stop() != 0) {
      HB_LOG_ERROR(kTag, "stopping the camera failed");
      return Status::kInternal;
    }
    return Status::kOk;
  }

  Status DeInit() override {
    std::lock_guard<std::mutex> frame_lock(frame_mutex_);
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_token_ != nullptr) {
      stop_token_->RequestStop();
      stop_token_.reset();
    }
    if (cam_ == nullptr) {
      return Status::kOk;
    }
    // deInit() stops the frames first when they run.
    const int deinit = cam_->deInit();
    cam_.reset();
    para_.reset();
    pool_.reset();
    pool_capacity_ = 0;
    return deinit == 0 ? Status::kOk : Status::kInternal;
  }

 private:
  Status CopyFrame(mipi_cam::VideoBuffer& raw, hobot::VideoFrame* frame,
                   StopToken* stop) {
    const uint32_t width = static_cast<uint32_t>(raw.width);
    const uint32_t height = static_cast<uint32_t>(raw.height);
    const int stride = raw.stride > 0 ? raw.stride : raw.width;
    if (width == 0 || height == 0 || width % 2 != 0 || height % 2 != 0 ||
        stride < raw.width) {
      HB_LOG_ERROR(kTag, "the camera gave a %dx%d frame with stride %d", raw.width,
                   raw.height, raw.stride);
      raw.return_empty_que();
      return Status::kInternal;
    }
    const size_t luma = static_cast<size_t>(width) * height;
    const size_t size = luma * 3 / 2;
    // Where the chroma rows start, and whether they are all there.
    const size_t uv_offset = raw.y_size != 0 ? raw.y_size : luma;
    const size_t uv_rows = height / 2;
    const size_t needed = uv_offset + (uv_rows - 1) * static_cast<size_t>(stride) + width;
    if (raw.buff.size() < needed) {
      HB_LOG_ERROR(kTag, "the camera gave %zu bytes for a %dx%d frame with stride %d, "
                 "at least %zu were expected",
                 raw.buff.size(), width, height, stride, needed);
      raw.return_empty_que();
      return Status::kInternal;
    }

    Status status = Status::kOk;
    hobot::BufferPtr buffer = AcquireBuffer(size, stop, &status);
    if (buffer == nullptr) {
      raw.return_empty_que();
      return status;
    }
    // Copy first, then give the camera's buffer back: the capture thread
    // fills a returned buffer in again right away.
    const uint8_t* src = reinterpret_cast<const uint8_t*>(raw.buff.data());
    uint8_t* dst = buffer->Data();
    if (stride == raw.width && uv_offset == luma) {
      std::memcpy(dst, src, size);  // the usual case: nothing is padded
    } else {
      for (uint32_t row = 0; row < height; ++row) {
        std::memcpy(dst + static_cast<size_t>(row) * width,
                    src + static_cast<size_t>(row) * stride, width);
      }
      for (uint32_t row = 0; row < uv_rows; ++row) {
        std::memcpy(dst + luma + static_cast<size_t>(row) * width,
                    src + uv_offset + static_cast<size_t>(row) * stride, width);
      }
    }
    raw.return_empty_que();
    buffer->SetSize(size);

    *frame = hobot::VideoFrame();
    frame->width = width;
    frame->height = height;
    frame->format = PixelFormat::kNV12;
    frame->data = buffer;
    frame->frame_id = ++frame_counter_;
    frame->channel = config_.channel >= 0 ? static_cast<uint32_t>(config_.channel) : 0;
    frame->timestamp_ns = raw.timestamp;
    frame->capture_ts_ns = raw.timestamp;
    return Status::kOk;
  }

  // A buffer of the frame size, from a pool that is made on the first frame
  // (that is when the size is known for certain) and remade if the size
  // changes. Buffers still handed out stay valid when a pool goes away.
  // Returns nullptr with the reason in *status.
  hobot::BufferPtr AcquireBuffer(size_t size, StopToken* stop, Status* status) {
    *status = Status::kOk;
    if (pool_capacity_ != size) {
      Status pool_status = Status::kOk;
      pool_ = hobot::BufferPool::Create(size, kFrameBuffers, &pool_status);
      pool_capacity_ = size;
      if (pool_ == nullptr) {
        HB_LOG_ERROR(kTag, "no memory for a pool of %zu frames of %zu bytes: %s",
                     kFrameBuffers, size, ToString(pool_status));
        *status = pool_status;
        return nullptr;
      }
    }
    hobot::BufferPtr buffer = pool_->Acquire(kPoolWaitMs, *stop, status);
    if (buffer == nullptr && *status == Status::kTimeout) {
      HB_LOG_WARN_ONCE(kTag, "all %zu frame buffers are held by consumers",
                       kFrameBuffers);
    }
    return buffer;
  }

  // Guards cam_, para_, stop_token_ and config_. Mutable because GetInfo()
  // only reads.
  std::mutex mutable mutex_;
  // Held for one whole GetFrame(): serializes it and keeps Stop() and
  // DeInit() away from the camera while it runs.
  std::mutex frame_mutex_;
  std::shared_ptr<mipi_cam::MipiCam> cam_;
  std::shared_ptr<mipi_cam::NodePara> para_;
  std::unique_ptr<StopToken> stop_token_;
  CameraConfig config_;

  hobot::BufferPoolPtr pool_;
  size_t pool_capacity_ = 0;
  uint32_t frame_counter_ = 0;
};

}  // namespace

std::unique_ptr<Camera> Camera::Create() {
  return std::unique_ptr<Camera>(new MipiCameraImpl());
}

}  // namespace mipi
}  // namespace hobot

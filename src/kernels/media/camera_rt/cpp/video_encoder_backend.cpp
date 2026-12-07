#include "video_encoder_backend.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef LINGTU_HAS_X264
#include <x264.h>
#endif

#ifdef LINGTU_HAS_HOBOT_MEDIACODEC
#include <hb_media_codec.h>
#include <hb_media_error.h>
#endif

namespace lingtu::drivers::camera::video {

bool annexb_contains_idr(const std::uint8_t* data, std::size_t len) noexcept {
  if (data == nullptr || len < 4u) {
    return false;
  }
  std::size_t i = 0;
  while (i + 3u < len) {
    if (data[i] == 0 && data[i + 1] == 0) {
      std::size_t sc = 0;
      if (data[i + 2] == 1) {
        sc = 3;
      } else if (i + 4u < len && data[i + 2] == 0 && data[i + 3] == 1) {
        sc = 4;
      }
      if (sc > 0 && i + sc < len) {
        if ((data[i + sc] & 0x1fu) == 5u) {
          return true;
        }
        i += sc + 1u;
        continue;
      }
    }
    ++i;
  }
  return false;
}

namespace {

std::string normalize_backend_name(const std::string& raw) {
  std::string lowered;
  lowered.reserve(raw.size());
  for (unsigned char ch : raw) {
    lowered.push_back(static_cast<char>(std::tolower(ch)));
  }
  if (lowered.empty() || lowered == "auto") {
    return "auto";
  }
  if (lowered == "hobot" || lowered == "hobot_h264" || lowered == "hb_mm_mc" ||
      lowered == "hobot_mediacodec") {
    return "hobot";
  }
  if (lowered == "v4l2" || lowered == "v4l2_h264" || lowered == "v4l2h264enc" ||
      lowered == "nvv4l2h264enc") {
    return "v4l2";
  }
  if (lowered == "x264" || lowered == "x264enc" || lowered == "libx264") {
    return "x264";
  }
  if (lowered == "synthetic") {
    return "synthetic";
  }
  return lowered;
}

#ifdef LINGTU_HAS_HOBOT_MEDIACODEC
class HobotMediaCodecBackend final : public VideoEncoderBackend {
 public:
  ~HobotMediaCodecBackend() override { close(); }

  const char* name() const noexcept override { return "hobot_h264"; }

  bool open(
      std::uint32_t width,
      std::uint32_t height,
      unsigned fps,
      unsigned bitrate_kbps) override {
    close();
    if (width == 0 || height == 0 || (width & 1u) != 0 || (height & 1u) != 0) {
      return false;
    }

    std::memset(&ctx_, 0, sizeof(ctx_));
    if (hb_mm_mc_get_default_context(MEDIA_CODEC_ID_H264, 1, &ctx_) != 0) {
      return false;
    }

    const unsigned safe_fps = std::max(1u, fps);
    const unsigned clamped_br = std::clamp(bitrate_kbps, 200u, 20000u);
    auto& enc = ctx_.video_enc_params;
    ctx_.encoder = true;
    ctx_.codec_id = MEDIA_CODEC_ID_H264;
    enc.width = static_cast<hb_s32>(width);
    enc.height = static_cast<hb_s32>(height);
    enc.pix_fmt = MC_PIXEL_FORMAT_NV12;
    enc.bitstream_buf_size = (width * height * 3u / 2u + 0x3ffu) & ~0x3ffu;
    enc.frame_buf_count = 3u;
    enc.external_frame_buf = false;
    enc.bitstream_buf_count = 3u;
    // Preset 2 is low-delay IPPP; preset 1 is all-Intra (~10x higher bitrate).
    enc.gop_params.gop_preset_idx = 2;
    enc.rot_degree = MC_CCW_0;
    enc.mir_direction = MC_DIRECTION_NONE;
    enc.frame_cropping_flag = false;
    enc.enable_user_pts = 1;
    enc.h264_enc_config.h264_profile = MC_H264_PROFILE_BP;
    enc.h264_enc_config.h264_level =
        (width <= 1280u && height <= 720u && safe_fps <= 30u)
            ? MC_H264_LEVEL3_1
            : MC_H264_LEVEL4;

    enc.rc_params.mode = MC_AV_RC_MODE_H264CBR;
    (void)hb_mm_mc_get_rate_control_config(&ctx_, &enc.rc_params);
    auto& cbr = enc.rc_params.h264_cbr_params;
    cbr.frame_rate = safe_fps;
    cbr.bit_rate = clamped_br;
    cbr.intra_period = std::max(safe_fps, safe_fps * 2u);
    // Keep Baseline CAVLC crisp on 640x480 without HVS texture smoothing.
    cbr.intra_qp = 24u;
    cbr.initial_rc_qp = 24u;
    cbr.vbv_buffer_size = 500;
    cbr.mb_level_rc_enalbe = 1u;
    cbr.min_qp_I = 16u;
    cbr.max_qp_I = 36u;
    cbr.min_qp_P = 16u;
    cbr.max_qp_P = 38u;
    cbr.min_qp_B = 16u;
    cbr.max_qp_B = 38u;
    cbr.hvs_qp_enable = 0u;
    cbr.hvs_qp_scale = 2u;
    cbr.max_delta_qp = 6u;

    if (hb_mm_mc_initialize(&ctx_) != 0) {
      std::memset(&ctx_, 0, sizeof(ctx_));
      return false;
    }
    initialized_ = true;
    // Hobot defaults to CABAC (1) and 8x8 transform (High Profile), both forbidden
    // in Baseline Profile (profile_idc=66) and breaking strict/hardware WebRTC decoders.
    mc_h264_entropy_params_t entropy{};
    entropy.entropy_coding_mode = 0u;  // CAVLC
    if (hb_mm_mc_set_entropy_config(&ctx_, &entropy) != 0) {
      close();
      return false;
    }
    mc_video_transform_params_t transform{};
    (void)hb_mm_mc_get_transform_config(&ctx_, &transform);
    transform.h264_transform.transform_8x8_enable = 0u;
    transform.h264_transform.user_scaling_list_enable = 0u;
    if (hb_mm_mc_set_transform_config(&ctx_, &transform) != 0) {
      close();
      return false;
    }
    if (hb_mm_mc_configure(&ctx_) != 0) {
      close();
      return false;
    }
    mc_av_codec_startup_params_t startup{};
    if (hb_mm_mc_start(&ctx_, &startup) != 0) {
      close();
      return false;
    }
    started_ = true;
    width_ = width;
    height_ = height;
    fps_ = std::max(1u, fps);
    bitrate_kbps_ = std::clamp(bitrate_kbps, 200u, 20000u);
    return true;
  }

  void close() noexcept override {
    if (started_) {
      (void)hb_mm_mc_stop(&ctx_);
      started_ = false;
    }
    if (initialized_) {
      (void)hb_mm_mc_release(&ctx_);
      initialized_ = false;
    }
    width_ = 0;
    height_ = 0;
  }

  bool set_bitrate_kbps(unsigned bitrate_kbps) override {
    if (!started_) {
      return false;
    }
    const unsigned clamped = std::clamp(bitrate_kbps, 200u, 20000u);
    if (clamped == bitrate_kbps_) {
      return true;
    }
    mc_rate_control_params_t rc{};
    if (hb_mm_mc_get_rate_control_config(&ctx_, &rc) != 0) {
      return false;
    }
    rc.mode = MC_AV_RC_MODE_H264CBR;
    rc.h264_cbr_params.bit_rate = clamped;
    rc.h264_cbr_params.frame_rate = fps_;
    rc.h264_cbr_params.intra_period = std::max(fps_, fps_ * 2u);
    if (hb_mm_mc_set_rate_control_config(&ctx_, &rc) != 0) {
      return false;
    }
    bitrate_kbps_ = clamped;
    return true;
  }

  bool encode_nv12(
      const std::uint8_t* nv12,
      std::uint32_t width,
      std::uint32_t height,
      std::uint64_t pts_us,
      bool force_keyframe,
      H264AccessUnit& out) override {
    if (!started_ || nv12 == nullptr || width != width_ || height != height_) {
      return false;
    }
    if (force_keyframe) {
      (void)hb_mm_mc_request_idr_frame(&ctx_);
    }

    media_codec_buffer_t in_buf{};
    if (hb_mm_mc_dequeue_input_buffer(&ctx_, &in_buf, 1000) != 0) {
      return false;
    }

    const std::size_t y_bytes = static_cast<std::size_t>(width) * height;
    const std::size_t uv_bytes = y_bytes / 2u;
    const std::uint32_t dst_stride =
        in_buf.vframe_buf.stride > 0 ? static_cast<std::uint32_t>(in_buf.vframe_buf.stride) : width;

    in_buf.type = MC_VIDEO_FRAME_BUFFER;
    in_buf.vframe_buf.width = static_cast<hb_s32>(width);
    in_buf.vframe_buf.height = static_cast<hb_s32>(height);
    in_buf.vframe_buf.pix_fmt = MC_PIXEL_FORMAT_NV12;
    in_buf.vframe_buf.pts = pts_us;
    in_buf.vframe_buf.frame_end = 0;
    in_buf.vframe_buf.size = static_cast<hb_u32>(
        static_cast<std::size_t>(dst_stride) * height * 3u / 2u);

    if (dst_stride == width &&
        in_buf.vframe_buf.vir_ptr[1] == in_buf.vframe_buf.vir_ptr[0] + y_bytes) {
      std::memcpy(in_buf.vframe_buf.vir_ptr[0], nv12, y_bytes + uv_bytes);
    } else {
      for (std::uint32_t row = 0; row < height; ++row) {
        std::memcpy(
            in_buf.vframe_buf.vir_ptr[0] + static_cast<std::size_t>(row) * dst_stride,
            nv12 + static_cast<std::size_t>(row) * width,
            width);
      }
      const std::uint32_t uv_h = height / 2u;
      const auto* src_uv = nv12 + y_bytes;
      for (std::uint32_t row = 0; row < uv_h; ++row) {
        std::memcpy(
            in_buf.vframe_buf.vir_ptr[1] + static_cast<std::size_t>(row) * dst_stride,
            src_uv + static_cast<std::size_t>(row) * width,
            width);
      }
    }

    if (hb_mm_mc_queue_input_buffer(&ctx_, &in_buf, 1000) != 0) {
      return false;
    }

    media_codec_buffer_t out_buf{};
    media_codec_output_buffer_info_t info{};
    if (hb_mm_mc_dequeue_output_buffer(&ctx_, &out_buf, &info, 1000) != 0) {
      return false;
    }

    out.annexb.assign(
        out_buf.vstream_buf.vir_ptr,
        out_buf.vstream_buf.vir_ptr + out_buf.vstream_buf.size);
    const hb_s32 nalu = info.video_stream_info.nalu_type;
    // Hobot hb_mm_mc leaves nalu_type == 0 (MC_H264_NALU_TYPE_I) on P-frames;
    // rely on IDR type or Annex-B NAL unit inspection instead.
    out.is_keyframe =
        (nalu == MC_H264_NALU_TYPE_IDR) ||
        annexb_contains_idr(out.annexb.data(), out.annexb.size());

    (void)hb_mm_mc_queue_output_buffer(&ctx_, &out_buf, 1000);
    return !out.annexb.empty();
  }

 private:
  media_codec_context_t ctx_{};
  bool initialized_{false};
  bool started_{false};
  std::uint32_t width_{0};
  std::uint32_t height_{0};
  unsigned fps_{30};
  unsigned bitrate_kbps_{2000};
};
#endif

#ifdef LINGTU_HAS_X264
class X264LibraryBackend final : public VideoEncoderBackend {
 public:
  ~X264LibraryBackend() override { close(); }

  const char* name() const noexcept override { return "x264"; }

  bool open(
      std::uint32_t width,
      std::uint32_t height,
      unsigned fps,
      unsigned bitrate_kbps) override {
    close();
    if (width == 0 || height == 0 || (width & 1u) != 0 || (height & 1u) != 0) {
      return false;
    }
    if (x264_param_default_preset(&param_, "ultrafast", "zerolatency") < 0) {
      return false;
    }
    param_.i_threads = 2;
    param_.b_sliced_threads = 1;
    param_.i_width = static_cast<int>(width);
    param_.i_height = static_cast<int>(height);
    param_.i_csp = X264_CSP_NV12;
    param_.i_fps_num = std::max(1u, fps);
    param_.i_fps_den = 1;
    param_.i_keyint_max = std::max(1, static_cast<int>(fps));
    param_.b_intra_refresh = 0;
    param_.i_bframe = 0;
    param_.b_repeat_headers = 1;
    param_.b_annexb = 1;
    param_.rc.i_rc_method = X264_RC_ABR;
    param_.rc.i_bitrate = static_cast<int>(std::clamp(bitrate_kbps, 200u, 20000u));
    param_.rc.i_vbv_max_bitrate = param_.rc.i_bitrate;
    param_.rc.i_vbv_buffer_size = param_.rc.i_bitrate;
    if (x264_param_apply_profile(&param_, "baseline") < 0) {
      return false;
    }
    enc_ = x264_encoder_open(&param_);
    if (enc_ == nullptr) {
      return false;
    }
    x264_picture_init(&pic_in_);
    pic_in_.img.i_csp = X264_CSP_NV12;
    pic_in_.img.i_plane = 2;
    pic_in_.img.i_stride[0] = static_cast<int>(width);
    pic_in_.img.i_stride[1] = static_cast<int>(width);
    width_ = width;
    height_ = height;
    bitrate_kbps_ = static_cast<unsigned>(param_.rc.i_bitrate);
    return true;
  }

  void close() noexcept override {
    if (enc_ != nullptr) {
      x264_encoder_close(enc_);
      enc_ = nullptr;
    }
    width_ = 0;
    height_ = 0;
  }

  bool set_bitrate_kbps(unsigned bitrate_kbps) override {
    if (enc_ == nullptr) {
      return false;
    }
    const unsigned clamped = std::clamp(bitrate_kbps, 200u, 20000u);
    if (clamped == bitrate_kbps_) {
      return true;
    }
    param_.rc.i_bitrate = static_cast<int>(clamped);
    param_.rc.i_vbv_max_bitrate = static_cast<int>(clamped);
    param_.rc.i_vbv_buffer_size = static_cast<int>(clamped);
    if (x264_encoder_reconfig(enc_, &param_) < 0) {
      return false;
    }
    bitrate_kbps_ = clamped;
    return true;
  }

  bool encode_nv12(
      const std::uint8_t* nv12,
      std::uint32_t width,
      std::uint32_t height,
      std::uint64_t pts_us,
      bool force_keyframe,
      H264AccessUnit& out) override {
    if (enc_ == nullptr || nv12 == nullptr || width != width_ || height != height_) {
      return false;
    }
    const std::size_t y_bytes = static_cast<std::size_t>(width) * height;
    pic_in_.img.plane[0] = const_cast<std::uint8_t*>(nv12);
    pic_in_.img.plane[1] = const_cast<std::uint8_t*>(nv12 + y_bytes);
    pic_in_.i_pts = static_cast<std::int64_t>(pts_us);
    pic_in_.i_type = force_keyframe ? X264_TYPE_IDR : X264_TYPE_AUTO;

    x264_nal_t* nals = nullptr;
    int i_nals = 0;
    x264_picture_t pic_out{};
    const int frame_size = x264_encoder_encode(enc_, &nals, &i_nals, &pic_in_, &pic_out);
    if (frame_size <= 0 || nals == nullptr || i_nals <= 0) {
      return false;
    }

    std::size_t total = 0;
    for (int i = 0; i < i_nals; ++i) {
      total += static_cast<std::size_t>(nals[i].i_payload);
    }
    out.annexb.clear();
    out.annexb.reserve(total);
    for (int i = 0; i < i_nals; ++i) {
      out.annexb.insert(
          out.annexb.end(), nals[i].p_payload, nals[i].p_payload + nals[i].i_payload);
    }
    out.is_keyframe = (pic_out.b_keyframe != 0) ||
                      annexb_contains_idr(out.annexb.data(), out.annexb.size());
    return !out.annexb.empty();
  }

 private:
  x264_t* enc_{nullptr};
  x264_param_t param_{};
  x264_picture_t pic_in_{};
  std::uint32_t width_{0};
  std::uint32_t height_{0};
  unsigned bitrate_kbps_{2000};
};
#endif

// Linux V4L2 stateful M2M H.264 hardware encoder (/dev/video* supporting NV12 -> H264).
class V4l2M2mH264Backend final : public VideoEncoderBackend {
 public:
  ~V4l2M2mH264Backend() override { close(); }

  const char* name() const noexcept override { return "v4l2_h264"; }

  static std::string probe_device() {
    if (const char* explicit_dev = std::getenv("LINGTU_VIDEO_V4L2_DEVICE")) {
      if (explicit_dev[0] != '\0' && supports_nv12_h264(explicit_dev)) {
        return explicit_dev;
      }
      return {};
    }
    DIR* dir = ::opendir("/dev");
    if (dir == nullptr) {
      return {};
    }
    std::string chosen;
    while (struct dirent* ent = ::readdir(dir)) {
      if (std::strncmp(ent->d_name, "video", 5) != 0) {
        continue;
      }
      const std::string path = std::string("/dev/") + ent->d_name;
      if (supports_nv12_h264(path.c_str())) {
        chosen = path;
        break;
      }
    }
    ::closedir(dir);
    return chosen;
  }

  bool open(
      std::uint32_t width,
      std::uint32_t height,
      unsigned fps,
      unsigned bitrate_kbps) override {
    close();
    const std::string dev = probe_device();
    if (dev.empty() || width == 0 || height == 0 || (width & 1u) != 0 || (height & 1u) != 0) {
      return false;
    }
    fd_ = ::open(dev.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
      return false;
    }

    // Configure CAPTURE (H264 bitstream) then OUTPUT (NV12 raw frame) formats.
    v4l2_format cap_fmt{};
    cap_fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    cap_fmt.fmt.pix_mp.width = width;
    cap_fmt.fmt.pix_mp.height = height;
    cap_fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
    cap_fmt.fmt.pix_mp.num_planes = 1;
    cap_fmt.fmt.pix_mp.plane_fmt[0].sizeimage = std::max<std::uint32_t>(512u * 1024u, width * height);
    if (xioctl(VIDIOC_S_FMT, &cap_fmt) < 0) {
      close();
      return false;
    }

    v4l2_format out_fmt{};
    out_fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    out_fmt.fmt.pix_mp.width = width;
    out_fmt.fmt.pix_mp.height = height;
    out_fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    out_fmt.fmt.pix_mp.num_planes = 1;
    out_fmt.fmt.pix_mp.plane_fmt[0].bytesperline = width;
    out_fmt.fmt.pix_mp.plane_fmt[0].sizeimage = width * height * 3u / 2u;
    if (xioctl(VIDIOC_S_FMT, &out_fmt) < 0) {
      close();
      return false;
    }

    set_ctrl(V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 1);
    set_ctrl(
        V4L2_CID_MPEG_VIDEO_HEADER_MODE,
        V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
    set_ctrl(V4L2_CID_MPEG_VIDEO_GOP_SIZE, static_cast<std::int32_t>(std::max(1u, fps)));
    set_bitrate_kbps(bitrate_kbps);

    if (!mmap_queue(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, out_bufs_) ||
        !mmap_queue(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, cap_bufs_)) {
      close();
      return false;
    }

    free_out_indices_.clear();
    free_out_indices_.reserve(out_bufs_.size());
    for (std::uint32_t i = 0; i < out_bufs_.size(); ++i) {
      free_out_indices_.push_back(i);
    }

    for (std::uint32_t i = 0; i < cap_bufs_.size(); ++i) {
      if (!qbuf(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, i, 0, 0)) {
        close();
        return false;
      }
    }

    int out_type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
    int cap_type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(VIDIOC_STREAMON, &out_type) < 0 || xioctl(VIDIOC_STREAMON, &cap_type) < 0) {
      close();
      return false;
    }

    streaming_ = true;
    width_ = width;
    height_ = height;
    out_aligned_height_ = std::max(height_, out_fmt.fmt.pix_mp.height);
    out_stride_ = out_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    if (out_stride_ < width_) {
      out_stride_ = width_;
    }
    out_sizeimage_ = out_fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
    return true;
  }

  void close() noexcept override {
    if (fd_ >= 0 && streaming_) {
      int out_type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
      int cap_type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      (void)xioctl(VIDIOC_STREAMOFF, &out_type);
      (void)xioctl(VIDIOC_STREAMOFF, &cap_type);
      streaming_ = false;
    }
    for (auto& b : out_bufs_) {
      if (b.addr != nullptr) {
        ::munmap(b.addr, b.length);
      }
    }
    for (auto& b : cap_bufs_) {
      if (b.addr != nullptr) {
        ::munmap(b.addr, b.length);
      }
    }
    out_bufs_.clear();
    cap_bufs_.clear();
    free_out_indices_.clear();
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    width_ = 0;
    height_ = 0;
    out_aligned_height_ = 0;
    out_stride_ = 0;
    out_sizeimage_ = 0;
  }

  bool set_bitrate_kbps(unsigned bitrate_kbps) override {
    if (fd_ < 0) {
      return false;
    }
    const unsigned clamped = std::clamp(bitrate_kbps, 200u, 20000u);
    return set_ctrl(V4L2_CID_MPEG_VIDEO_BITRATE, static_cast<std::int32_t>(clamped * 1000u));
  }

  bool encode_nv12(
      const std::uint8_t* nv12,
      std::uint32_t width,
      std::uint32_t height,
      std::uint64_t pts_us,
      bool force_keyframe,
      H264AccessUnit& out) override {
    if (!streaming_ || nv12 == nullptr || width != width_ || height != height_) {
      return false;
    }
    if (force_keyframe) {
      (void)set_ctrl(V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 1);
    }

    std::uint32_t out_idx = 0;
    if (!free_out_indices_.empty()) {
      out_idx = free_out_indices_.back();
      free_out_indices_.pop_back();
    } else {
      v4l2_buffer dq{};
      v4l2_plane planes[1]{};
      dq.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
      dq.memory = V4L2_MEMORY_MMAP;
      dq.length = 1;
      dq.m.planes = planes;
      if (!dqbuf_with_poll(dq)) {
        return false;
      }
      out_idx = dq.index;
    }

    const std::size_t y_bytes = static_cast<std::size_t>(width) * height;
    const std::size_t uv_h = height / 2u;
    const std::size_t aligned_h = std::max<std::size_t>(height, out_aligned_height_);
    auto* dst = static_cast<std::uint8_t*>(out_bufs_[out_idx].addr);
    const std::size_t used_bytes = std::max(
        static_cast<std::size_t>(out_stride_) * (aligned_h + uv_h),
        out_sizeimage_);
    if (used_bytes > out_bufs_[out_idx].length) {
      free_out_indices_.push_back(out_idx);
      return false;
    }
    if (out_stride_ == width && aligned_h == height) {
      std::memcpy(dst, nv12, y_bytes + y_bytes / 2u);
    } else {
      for (std::uint32_t r = 0; r < height; ++r) {
        std::memcpy(
            dst + static_cast<std::size_t>(r) * out_stride_,
            nv12 + static_cast<std::size_t>(r) * width,
            width);
      }
      const std::uint8_t* uv_src = nv12 + y_bytes;
      std::uint8_t* uv_dst = dst + aligned_h * out_stride_;
      for (std::size_t r = 0; r < uv_h; ++r) {
        std::memcpy(uv_dst + r * out_stride_, uv_src + r * width, width);
      }
    }
    if (!qbuf(V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, out_idx, used_bytes, pts_us)) {
      free_out_indices_.push_back(out_idx);
      return false;
    }

    v4l2_buffer cap_dq{};
    v4l2_plane cap_planes[1]{};
    cap_dq.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    cap_dq.memory = V4L2_MEMORY_MMAP;
    cap_dq.length = 1;
    cap_dq.m.planes = cap_planes;
    if (!dqbuf_with_poll(cap_dq)) {
      return false;
    }
    const std::size_t bytes_used =
        std::min<std::size_t>(cap_planes[0].bytesused, cap_bufs_[cap_dq.index].length);
    const auto* src = static_cast<const std::uint8_t*>(cap_bufs_[cap_dq.index].addr);
    out.annexb.assign(src, src + bytes_used);
    out.is_keyframe = ((cap_dq.flags & V4L2_BUF_FLAG_KEYFRAME) != 0) ||
                      annexb_contains_idr(out.annexb.data(), out.annexb.size());
    (void)qbuf(V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, cap_dq.index, 0, 0);
    return !out.annexb.empty();
  }

 private:
  struct MmapBuf {
    void* addr{nullptr};
    std::size_t length{0};
  };

  int xioctl(unsigned long req, void* arg) const noexcept {
    int rc = 0;
    do {
      rc = ::ioctl(fd_, req, arg);
    } while (rc < 0 && errno == EINTR);
    return rc;
  }

  static bool supports_nv12_h264(const char* dev) {
    const int fd = ::open(dev, O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      return false;
    }
    v4l2_capability cap{};
    bool ok = ::ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0 &&
              (cap.capabilities & V4L2_CAP_VIDEO_M2M_MPLANE) != 0;
    if (ok) {
      v4l2_fmtdesc desc{};
      desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      bool has_h264 = false;
      while (::ioctl(fd, VIDIOC_ENUM_FMT, &desc) == 0) {
        if (desc.pixelformat == V4L2_PIX_FMT_H264) {
          has_h264 = true;
          break;
        }
        ++desc.index;
      }
      ok = has_h264;
    }
    ::close(fd);
    return ok;
  }

  bool set_ctrl(std::uint32_t id, std::int32_t val) const noexcept {
    v4l2_control ctrl{};
    ctrl.id = id;
    ctrl.value = val;
    return xioctl(VIDIOC_S_CTRL, &ctrl) == 0;
  }

  bool mmap_queue(std::uint32_t type, std::vector<MmapBuf>& out) {
    v4l2_requestbuffers req{};
    req.count = 3;
    req.type = type;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(VIDIOC_REQBUFS, &req) < 0 || req.count == 0) {
      return false;
    }
    out.resize(req.count);
    for (std::uint32_t i = 0; i < req.count; ++i) {
      v4l2_buffer buf{};
      v4l2_plane planes[1]{};
      buf.type = type;
      buf.memory = V4L2_MEMORY_MMAP;
      buf.index = i;
      buf.length = 1;
      buf.m.planes = planes;
      if (xioctl(VIDIOC_QUERYBUF, &buf) < 0) {
        return false;
      }
      void* p = ::mmap(
          nullptr, planes[0].length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, planes[0].m.mem_offset);
      if (p == MAP_FAILED) {
        return false;
      }
      out[i].addr = p;
      out[i].length = planes[0].length;
    }
    return true;
  }

  bool qbuf(std::uint32_t type, std::uint32_t index, std::size_t bytes_used, std::uint64_t pts_us) {
    v4l2_buffer buf{};
    v4l2_plane planes[1]{};
    buf.type = type;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    buf.length = 1;
    buf.m.planes = planes;
    if (bytes_used > 0) {
      planes[0].bytesused = static_cast<std::uint32_t>(bytes_used);
      buf.timestamp.tv_sec = static_cast<time_t>(pts_us / 1000000ull);
      buf.timestamp.tv_usec = static_cast<suseconds_t>(pts_us % 1000000ull);
    }
    return xioctl(VIDIOC_QBUF, &buf) == 0;
  }

  bool dqbuf_with_poll(v4l2_buffer& buf) const {
    const short want =
        (buf.type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE ||
         buf.type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
            ? POLLIN
            : POLLOUT;
    for (int attempt = 0; attempt < 20; ++attempt) {
      if (xioctl(VIDIOC_DQBUF, &buf) == 0) {
        return true;
      }
      if (errno != EAGAIN) {
        return false;
      }
      pollfd pfd{fd_, want, 0};
      const int prc = ::poll(&pfd, 1, 50);
      if (prc < 0) {
        if (errno == EINTR) {
          continue;
        }
        return false;
      }
      if (prc == 0) {
        return false;
      }
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        return false;
      }
    }
    return false;
  }

  int fd_{-1};
  bool streaming_{false};
  std::uint32_t width_{0};
  std::uint32_t height_{0};
  std::uint32_t out_aligned_height_{0};
  std::uint32_t out_stride_{0};
  std::size_t out_sizeimage_{0};
  std::vector<std::uint32_t> free_out_indices_;
  std::vector<MmapBuf> out_bufs_;
  std::vector<MmapBuf> cap_bufs_;
};

class SyntheticH264Backend final : public VideoEncoderBackend {
 public:
  const char* name() const noexcept override { return "synthetic"; }

  bool open(
      std::uint32_t width,
      std::uint32_t height,
      unsigned /*fps*/,
      unsigned bitrate_kbps) override {
    if (width == 0 || height == 0 || (width & 1u) != 0 || (height & 1u) != 0) {
      return false;
    }
    width_ = width;
    height_ = height;
    bitrate_kbps_ = bitrate_kbps;
    frame_index_ = 0;
    return true;
  }

  void close() noexcept override {
    width_ = 0;
    height_ = 0;
  }

  bool set_bitrate_kbps(unsigned bitrate_kbps) override {
    bitrate_kbps_ = std::clamp(bitrate_kbps, 200u, 20000u);
    return true;
  }

  bool encode_nv12(
      const std::uint8_t* nv12,
      std::uint32_t width,
      std::uint32_t height,
      std::uint64_t /*pts_us*/,
      bool force_keyframe,
      H264AccessUnit& out) override {
    if (nv12 == nullptr || width != width_ || height != height_) {
      return false;
    }
    const bool idr = force_keyframe || (frame_index_ % 30u == 0u);
    ++frame_index_;
    out.annexb.clear();
    if (idr) {
      static constexpr std::uint8_t kSpsPpsIdr[] = {
          0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0xe0, 0x1f, 0xda, 0x02, 0x80, 0xf6, 0x40,
          0x00, 0x00, 0x00, 0x01, 0x68, 0xce, 0x3c, 0x80,
          0x00, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x21, 0xaa, 0xbb,
      };
      out.annexb.assign(std::begin(kSpsPpsIdr), std::end(kSpsPpsIdr));
      out.annexb.push_back(nv12[0]);
    } else {
      static constexpr std::uint8_t kSlice[] = {0x00, 0x00, 0x00, 0x01, 0x41, 0x9a, 0x01};
      out.annexb.assign(std::begin(kSlice), std::end(kSlice));
      out.annexb.push_back(nv12[0]);
    }
    out.is_keyframe = idr;
    return true;
  }

 private:
  std::uint32_t width_{0};
  std::uint32_t height_{0};
  unsigned bitrate_kbps_{2000};
  std::uint64_t frame_index_{0};
};

}  // namespace

std::unique_ptr<VideoEncoderBackend> create_video_encoder_backend(
    const std::string& requested) {
  const std::string key = normalize_backend_name(requested);

  if (key == "hobot") {
#ifdef LINGTU_HAS_HOBOT_MEDIACODEC
    return std::make_unique<HobotMediaCodecBackend>();
#else
    throw std::runtime_error("hobot MediaCodec backend is not compiled on this host");
#endif
  }

  if (key == "v4l2") {
    if (V4l2M2mH264Backend::probe_device().empty()) {
      throw std::runtime_error("no V4L2 M2M H264 encoder device found under /dev/video*");
    }
    return std::make_unique<V4l2M2mH264Backend>();
  }

  if (key == "x264") {
#ifdef LINGTU_HAS_X264
    return std::make_unique<X264LibraryBackend>();
#else
    throw std::runtime_error("libx264 development library was not available at build time");
#endif
  }

  if (key == "synthetic") {
    return std::make_unique<SyntheticH264Backend>();
  }

  if (key == "auto") {
#ifdef LINGTU_HAS_HOBOT_MEDIACODEC
    return std::make_unique<HobotMediaCodecBackend>();
#endif
    if (!V4l2M2mH264Backend::probe_device().empty()) {
      return std::make_unique<V4l2M2mH264Backend>();
    }
#ifdef LINGTU_HAS_X264
    return std::make_unique<X264LibraryBackend>();
#endif
    throw std::runtime_error("no supported H264 encoder backend available for auto selection");
  }

  throw std::runtime_error("unsupported video encoder backend: " + requested);
}

}  // namespace lingtu::drivers::camera::video

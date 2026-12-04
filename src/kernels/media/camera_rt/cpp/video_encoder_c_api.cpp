#include "video_encoder_backend.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <string>

namespace video = lingtu::drivers::camera::video;

struct LtVideoEnc {
  std::unique_ptr<video::VideoEncoderBackend> backend;
  video::H264AccessUnit last_au;
};

namespace {

void copy_error(const char* msg, char* err_buf, std::size_t err_cap) noexcept {
  if (err_buf == nullptr || err_cap == 0) {
    return;
  }
  const char* text = msg != nullptr ? msg : "unknown encoder error";
  std::snprintf(err_buf, err_cap, "%s", text);
}

}  // namespace

extern "C" {

LtVideoEnc* lt_video_enc_create(
    const char* requested,
    char* err_buf,
    std::size_t err_cap) noexcept {
  try {
    auto handle = std::make_unique<LtVideoEnc>();
    handle->backend = video::create_video_encoder_backend(
        requested != nullptr ? std::string(requested) : std::string("auto"));
    return handle.release();
  } catch (const std::exception& exc) {
    copy_error(exc.what(), err_buf, err_cap);
    return nullptr;
  } catch (...) {
    copy_error("unexpected C++ exception creating video encoder", err_buf, err_cap);
    return nullptr;
  }
}

void lt_video_enc_destroy(LtVideoEnc* enc) noexcept {
  if (enc == nullptr) {
    return;
  }
  if (enc->backend) {
    enc->backend->close();
  }
  delete enc;
}

const char* lt_video_enc_name(const LtVideoEnc* enc) noexcept {
  if (enc == nullptr || !enc->backend) {
    return "";
  }
  return enc->backend->name();
}

int lt_video_enc_open(
    LtVideoEnc* enc,
    std::uint32_t width,
    std::uint32_t height,
    std::uint32_t fps,
    std::uint32_t bitrate_kbps) noexcept {
  if (enc == nullptr || !enc->backend) {
    return 0;
  }
  try {
    return enc->backend->open(width, height, fps, bitrate_kbps) ? 1 : 0;
  } catch (...) {
    return 0;
  }
}

void lt_video_enc_close(LtVideoEnc* enc) noexcept {
  if (enc != nullptr && enc->backend) {
    enc->backend->close();
  }
}

int lt_video_enc_set_bitrate(LtVideoEnc* enc, std::uint32_t bitrate_kbps) noexcept {
  if (enc == nullptr || !enc->backend) {
    return 0;
  }
  try {
    return enc->backend->set_bitrate_kbps(bitrate_kbps) ? 1 : 0;
  } catch (...) {
    return 0;
  }
}

int lt_video_enc_encode_nv12(
    LtVideoEnc* enc,
    const std::uint8_t* nv12,
    std::uint32_t width,
    std::uint32_t height,
    std::uint64_t pts_us,
    int force_keyframe,
    const std::uint8_t** out_data,
    std::size_t* out_len,
    int* out_is_keyframe) noexcept {
  if (enc == nullptr || !enc->backend || out_data == nullptr || out_len == nullptr ||
      out_is_keyframe == nullptr) {
    return 0;
  }
  *out_data = nullptr;
  *out_len = 0;
  *out_is_keyframe = 0;
  try {
    enc->last_au.annexb.clear();
    enc->last_au.is_keyframe = false;
    if (!enc->backend->encode_nv12(
            nv12, width, height, pts_us, force_keyframe != 0, enc->last_au)) {
      return 0;
    }
    *out_data = enc->last_au.annexb.data();
    *out_len = enc->last_au.annexb.size();
    *out_is_keyframe = enc->last_au.is_keyframe ? 1 : 0;
    return 1;
  } catch (...) {
    return 0;
  }
}

}  // extern "C"

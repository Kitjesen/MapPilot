#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace lingtu::drivers::camera::video {

struct H264AccessUnit {
  std::vector<std::uint8_t> annexb;
  bool is_keyframe{false};
};

class VideoEncoderBackend {
 public:
  virtual ~VideoEncoderBackend() = default;

  virtual const char* name() const noexcept = 0;
  virtual bool open(
      std::uint32_t width,
      std::uint32_t height,
      unsigned fps,
      unsigned bitrate_kbps) = 0;
  virtual void close() noexcept = 0;
  virtual bool set_bitrate_kbps(unsigned bitrate_kbps) = 0;
  virtual bool encode_nv12(
      const std::uint8_t* nv12,
      std::uint32_t width,
      std::uint32_t height,
      std::uint64_t pts_us,
      bool force_keyframe,
      H264AccessUnit& out) = 0;
};

// Create the requested H.264 NV12 backend ("auto", "hobot", "v4l2", "x264", "synthetic").
// Throws std::runtime_error when an explicitly requested backend is unavailable.
std::unique_ptr<VideoEncoderBackend> create_video_encoder_backend(
    const std::string& requested);

// Detect whether an Annex-B buffer contains an IDR NAL unit (type 5).
bool annexb_contains_idr(const std::uint8_t* data, std::size_t len) noexcept;

}  // namespace lingtu::drivers::camera::video

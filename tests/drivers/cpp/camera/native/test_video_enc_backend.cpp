#include "video/video_encoder_backend.hpp"

#include <cassert>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace video = lingtu::drivers::camera::video;

namespace {

std::vector<std::uint8_t> make_nv12(std::uint32_t w, std::uint32_t h, std::uint8_t y_val) {
  std::vector<std::uint8_t> buf(static_cast<std::size_t>(w) * h * 3u / 2u, 0x80u);
  for (std::size_t i = 0; i < static_cast<std::size_t>(w) * h; ++i) {
    buf[i] = static_cast<std::uint8_t>(y_val + (i % 17u));
  }
  return buf;
}

void test_synthetic_backend() {
  auto enc = video::create_video_encoder_backend("synthetic");
  assert(enc != nullptr);
  assert(std::string(enc->name()) == "synthetic");
  assert(!enc->open(63, 48, 30, 1000));
  assert(enc->open(64, 48, 30, 1500));

  video::H264AccessUnit au;
  auto nv12 = make_nv12(64, 48, 40);
  assert(enc->encode_nv12(nv12.data(), 64, 48, 0, false, au));
  assert(au.is_keyframe);
  assert(video::annexb_contains_idr(au.annexb.data(), au.annexb.size()));

  assert(enc->encode_nv12(nv12.data(), 64, 48, 33333, false, au));
  assert(!au.is_keyframe);
  assert(!video::annexb_contains_idr(au.annexb.data(), au.annexb.size()));

  assert(enc->set_bitrate_kbps(900));
  assert(enc->encode_nv12(nv12.data(), 64, 48, 66666, true, au));
  assert(au.is_keyframe);
  assert(video::annexb_contains_idr(au.annexb.data(), au.annexb.size()));
  enc->close();
}

void test_unknown_backend_throws() {
  bool threw = false;
  try {
    (void)video::create_video_encoder_backend("definitely_unknown_backend");
  } catch (const std::runtime_error&) {
    threw = true;
  }
  assert(threw);
}

#ifdef LINGTU_HAS_X264
void test_x264_backend() {
  auto enc = video::create_video_encoder_backend("x264enc");
  assert(enc != nullptr);
  assert(std::string(enc->name()) == "x264");
  assert(enc->open(64, 48, 30, 1200));

  video::H264AccessUnit au;
  auto nv12_0 = make_nv12(64, 48, 30);
  assert(enc->encode_nv12(nv12_0.data(), 64, 48, 0, true, au));
  assert(!au.annexb.empty());
  assert(au.is_keyframe);
  assert(video::annexb_contains_idr(au.annexb.data(), au.annexb.size()));

  auto nv12_1 = make_nv12(64, 48, 60);
  assert(enc->encode_nv12(nv12_1.data(), 64, 48, 33333, false, au));
  assert(!au.annexb.empty());

  assert(enc->set_bitrate_kbps(700));
  auto nv12_2 = make_nv12(64, 48, 90);
  assert(enc->encode_nv12(nv12_2.data(), 64, 48, 66666, true, au));
  assert(!au.annexb.empty());
  assert(au.is_keyframe);
  assert(video::annexb_contains_idr(au.annexb.data(), au.annexb.size()));
  enc->close();
}
#endif

}  // namespace

int main() {
  test_synthetic_backend();
  test_unknown_backend_throws();
#ifdef LINGTU_HAS_X264
  test_x264_backend();
#endif
  return 0;
}

#include <lingtu/settings.hpp>

#include "image_transform.hpp"
#include "message/generated/cdr_messages.hpp"
#include "message/generated/topics.hpp"
#include "shm_reader.hpp"
#include "transport/zenoh/bus.hpp"
#include "video/video_encoder_backend.hpp"

#include <signal.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
namespace shm = lingtu::drivers::camera::shm;
namespace transform = lingtu::drivers::camera::transform;
namespace video = lingtu::drivers::camera::video;
namespace zenoh_bus = lingtu::zenoh_bus;
using Clock = std::chrono::steady_clock;

volatile sig_atomic_t stopping = 0;
void request_stop(int) { stopping = 1; }

struct Options {
  std::string color_shm{lingtu::settings::camera::camera::shm::color};
  std::string encoder{"auto"};
  std::string metrics_path;
  unsigned fps{lingtu::settings::camera::camera::video::fps};
  unsigned min_bitrate_kbps{500};
  unsigned start_bitrate_kbps{2000};
  unsigned max_bitrate_kbps{4000};
  unsigned max_age_ms{lingtu::settings::camera::camera::video::max_age_ms};
  unsigned idle_timeout_ms{0};
  unsigned metrics_interval_ms{lingtu::settings::camera::camera::video::metrics_interval_ms};
  int rotate_deg{0};
  int domain_id{0};
  bool always_encode{false};
};

unsigned parse_uint(const std::string& text, const std::string& key, bool allow_zero = false) {
  if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos) {
    throw std::invalid_argument(key + " requires a non-negative integer");
  }
  const auto val = std::stoull(text);
  if ((!allow_zero && val == 0) || val > std::numeric_limits<unsigned>::max()) {
    throw std::invalid_argument(key + " is out of range");
  }
  return static_cast<unsigned>(val);
}

int parse_int(const std::string& text, const std::string& key) {
  try {
    std::size_t idx = 0;
    const long val = std::stol(text, &idx, 10);
    if (idx != text.size() || val < std::numeric_limits<int>::min() ||
        val > std::numeric_limits<int>::max()) {
      throw std::invalid_argument(key + " requires an integer");
    }
    return static_cast<int>(val);
  } catch (const std::invalid_argument&) {
    throw;
  } catch (const std::exception&) {
    throw std::invalid_argument(key + " requires an integer");
  }
}

unsigned bps_or_kbps_to_kbps(unsigned raw) noexcept {
  return raw > 50000u ? std::max(100u, raw / 1000u) : std::max(100u, raw);
}

unsigned env_uint(const char* name, unsigned fallback) {
  const char* raw = std::getenv(name);
  if (!raw || !*raw) {
    return fallback;
  }
  return static_cast<unsigned>(std::strtoul(raw, nullptr, 10));
}

int env_int(const char* name, int fallback) {
  const char* raw = std::getenv(name);
  if (!raw || !*raw) {
    return fallback;
  }
  return std::atoi(raw);
}

std::string env_str(const char* name, const std::string& fallback) {
  const char* raw = std::getenv(name);
  return (raw && *raw) ? std::string(raw) : fallback;
}

void print_usage() {
  std::cout << "lingtu_video_enc: POSIX SHM -> NV12 -> H.264 -> Zenoh (/camera/color/h264)\n"
               "  --color-shm NAME           POSIX color SHM name\n"
               "  --encoder BACKEND          auto|hobot|v4l2|x264|synthetic\n"
               "  --fps N                    target frame rate (1..120)\n"
               "  --bitrate-kbps N           target bitrate in kbps\n"
               "  --min-bitrate N            min bitrate (kbps, or bps if >50000)\n"
               "  --start-bitrate N          start bitrate (kbps, or bps if >50000)\n"
               "  --max-bitrate N            max bitrate (kbps, or bps if >50000)\n"
               "  --max-age-ms N             maximum SHM frame age\n"
               "  --idle-timeout-ms N        fail if no fresh SHM frame (0 = wait forever)\n"
               "  --rotate DEG               fallback rotation if SHM not upright (0|90|180|270)\n"
               "  --domain-id N              Zenoh domain id\n"
               "  --metrics FILE             optional JSONL metrics file\n"
               "  --metrics-interval-ms N    metrics cadence in ms\n"
               "  --always-encode 0|1        encode even with zero matching Zenoh subscribers\n";
}

Options parse_args(int argc, char** argv) {
  Options opt;
  opt.encoder = env_str("LINGTU_VIDEO_ENCODER", "auto");
  opt.domain_id = env_int("LINGTU_DDS_DOMAIN_ID", 0);
  opt.min_bitrate_kbps = bps_or_kbps_to_kbps(
      env_uint("LINGTU_VIDEO_MIN_BITRATE", lingtu::settings::camera::camera::video::min_bitrate));
  opt.start_bitrate_kbps = bps_or_kbps_to_kbps(
      env_uint("LINGTU_VIDEO_START_BITRATE", lingtu::settings::camera::camera::video::start_bitrate));
  opt.max_bitrate_kbps = bps_or_kbps_to_kbps(
      env_uint("LINGTU_VIDEO_MAX_BITRATE", lingtu::settings::camera::camera::video::max_bitrate));
  opt.rotate_deg = transform::normalizeRotation(env_int("LINGTU_VIDEO_ROTATE", 0));

  for (int i = 1; i < argc; ++i) {
    const std::string key = argv[i];
    if (key == "--help" || key == "-h") {
      print_usage();
      std::exit(0);
    }
    if (i + 1 >= argc) {
      throw std::invalid_argument("missing value for " + key);
    }
    const std::string val = argv[++i];
    if (key == "--color-shm") opt.color_shm = val;
    else if (key == "--encoder") opt.encoder = val;
    else if (key == "--fps") opt.fps = parse_uint(val, key);
    else if (key == "--bitrate-kbps") opt.start_bitrate_kbps = parse_uint(val, key);
    else if (key == "--min-bitrate") opt.min_bitrate_kbps = bps_or_kbps_to_kbps(parse_uint(val, key));
    else if (key == "--start-bitrate") opt.start_bitrate_kbps = bps_or_kbps_to_kbps(parse_uint(val, key));
    else if (key == "--max-bitrate") opt.max_bitrate_kbps = bps_or_kbps_to_kbps(parse_uint(val, key));
    else if (key == "--max-age-ms") opt.max_age_ms = parse_uint(val, key);
    else if (key == "--idle-timeout-ms") opt.idle_timeout_ms = parse_uint(val, key, true);
    else if (key == "--rotate") opt.rotate_deg = transform::normalizeRotation(parse_int(val, key));
    else if (key == "--domain-id") opt.domain_id = parse_int(val, key);
    else if (key == "--metrics") opt.metrics_path = (val == "-") ? "" : val;
    else if (key == "--metrics-interval-ms") opt.metrics_interval_ms = parse_uint(val, key);
    else if (key == "--always-encode") opt.always_encode = parse_uint(val, key, true) != 0;
    else throw std::invalid_argument("unknown option: " + key);
  }
  if (opt.fps > 120u) {
    throw std::invalid_argument("--fps must be at most 120");
  }
  opt.min_bitrate_kbps = std::min(opt.min_bitrate_kbps, opt.start_bitrate_kbps);
  opt.max_bitrate_kbps = std::max(opt.max_bitrate_kbps, opt.start_bitrate_kbps);
  return opt;
}

std::string json_escape(const std::string& raw) {
  std::string out;
  out.reserve(raw.size());
  for (char ch : raw) {
    if (ch == '\\' || ch == '"') out.push_back('\\');
    if (ch == '\n') out += "\\n";
    else if (ch != '\r') out.push_back(ch);
  }
  return out;
}

const std::uint8_t* prepare_nv12_frame(
    const shm::ColorFrame& frame,
    int fallback_rotate_deg,
    std::vector<std::uint8_t>& packed_scratch,
    std::vector<std::uint8_t>& nv12_scratch,
    std::uint32_t& out_w,
    std::uint32_t& out_h,
    int& applied_rotate_deg) {
  if (frame.width == 0 || frame.height == 0 || (frame.width & 1u) != 0 || (frame.height & 1u) != 0) {
    throw std::invalid_argument("H264 encoder requires positive even frame dimensions");
  }
  applied_rotate_deg = frame.upright() ? 0 : fallback_rotate_deg;

  if (frame.encoding == "nv12") {
    const std::size_t expected_rows = static_cast<std::size_t>(frame.height) * 3u / 2u;
    if (frame.stride < frame.width ||
        frame.payload.size() < static_cast<std::size_t>(frame.stride) * expected_rows) {
      throw std::invalid_argument("truncated NV12 SHM frame payload");
    }
    const std::uint8_t* tight_nv12 = frame.payload.data();
    if (frame.stride != frame.width) {
      const std::size_t tight_size = static_cast<std::size_t>(frame.width) * expected_rows;
      packed_scratch.resize(tight_size);
      for (std::size_t row = 0; row < expected_rows; ++row) {
        std::memcpy(
            packed_scratch.data() + row * frame.width,
            frame.payload.data() + row * frame.stride,
            frame.width);
      }
      tight_nv12 = packed_scratch.data();
    }
    if (applied_rotate_deg == 0) {
      out_w = frame.width;
      out_h = frame.height;
      return tight_nv12;
    }
    transform::rotateNv12(
        tight_nv12, frame.width, frame.height, applied_rotate_deg, nv12_scratch, out_w, out_h);
    return nv12_scratch.data();
  }

  if (frame.encoding == "rgb8" || frame.encoding == "bgr8") {
    const std::uint32_t tight_stride = frame.width * 3u;
    if (frame.stride < tight_stride ||
        frame.payload.size() < static_cast<std::size_t>(frame.stride) * frame.height) {
      throw std::invalid_argument("truncated packed color SHM frame payload");
    }
    const std::uint8_t* tight_rgb = frame.payload.data();
    if (frame.stride != tight_stride) {
      packed_scratch.resize(static_cast<std::size_t>(tight_stride) * frame.height);
      for (std::uint32_t row = 0; row < frame.height; ++row) {
        std::memcpy(
            packed_scratch.data() + static_cast<std::size_t>(row) * tight_stride,
            frame.payload.data() + static_cast<std::size_t>(row) * frame.stride,
            tight_stride);
      }
      tight_rgb = packed_scratch.data();
    }
    transform::packedColorToNv12(
        tight_rgb,
        frame.width,
        frame.height,
        frame.encoding == "bgr8",
        applied_rotate_deg,
        nv12_scratch,
        out_w,
        out_h);
    return nv12_scratch.data();
  }

  throw std::invalid_argument("unsupported SHM color encoding: " + frame.encoding);
}

std::unique_ptr<video::VideoEncoderBackend> open_backend_with_fallback(
    const std::string& requested,
    std::uint32_t width,
    std::uint32_t height,
    unsigned fps,
    unsigned bitrate_kbps) {
  auto backend = video::create_video_encoder_backend(requested);
  if (backend->open(width, height, fps, bitrate_kbps)) {
    return backend;
  }
  if (requested == "auto" && std::string(backend->name()) != "x264") {
    std::cerr << "lingtu_video_enc: backend " << backend->name()
              << " failed to open " << width << 'x' << height
              << ", falling back to x264\n";
    auto fallback = video::create_video_encoder_backend("x264");
    if (fallback->open(width, height, fps, bitrate_kbps)) {
      return fallback;
    }
  }
  throw std::runtime_error(
      std::string("failed to open video encoder backend '") + backend->name() + "'");
}

}  // namespace

int main(int argc, char** argv) {
  struct sigaction act {};
  act.sa_handler = request_stop;
  sigemptyset(&act.sa_mask);
  sigaction(SIGINT, &act, nullptr);
  sigaction(SIGTERM, &act, nullptr);

  try {
    const Options opt = parse_args(argc, argv);

    std::ofstream metrics_file;
    if (!opt.metrics_path.empty()) {
      metrics_file.open(opt.metrics_path, std::ios::app);
      if (!metrics_file) {
        throw std::runtime_error("cannot open metrics file: " + opt.metrics_path);
      }
    }
    std::ostream& metrics_out = opt.metrics_path.empty() ? std::cerr : metrics_file;
    auto emit_json = [&](const std::string& line) {
      metrics_out << line << '\n';
      metrics_out.flush();
    };

    shm::ColorReader reader(opt.color_shm);
    zenoh_bus::Session session(opt.domain_id);
    zenoh_bus::Publisher<lingtu::msg::EncodedVideoFrame> h264_pub(
        session, lingtu::message::kCameraH264);
    zenoh_bus::Subscriber<lingtu::msg::VideoControlCommand> ctrl_sub(
        session, lingtu::message::kCameraVideoControl);

    std::unique_ptr<video::VideoEncoderBackend> backend;
    std::uint64_t generation = 0;
    std::uint32_t enc_w = 0;
    std::uint32_t enc_h = 0;
    unsigned current_bitrate_kbps = opt.start_bitrate_kbps;
    bool pending_idr = true;
    bool had_subscriber = false;

    std::uint64_t encoded_frames = 0;
    std::uint64_t encoded_keyframes = 0;
    std::uint64_t encoded_bytes = 0;
    std::uint64_t dropped_stale = 0;

    const auto interval = std::chrono::nanoseconds(1000000000ULL / opt.fps);
    const auto max_age_ns = static_cast<std::uint64_t>(opt.max_age_ms) * 1000000ULL;
    auto next_tick = Clock::now();
    auto last_fresh = Clock::now();
    auto next_metrics = Clock::now() + std::chrono::milliseconds(opt.metrics_interval_ms);

    shm::ColorFrame frame;
    std::vector<std::uint8_t> packed_scratch;
    std::vector<std::uint8_t> nv12_scratch;
    video::H264AccessUnit au;

    std::cerr << "lingtu_video_enc: color_shm=" << opt.color_shm
              << " encoder=" << opt.encoder
              << " fps=" << opt.fps
              << " bitrate_kbps=" << current_bitrate_kbps
              << " domain=" << opt.domain_id << '\n';

    while (!stopping) {
      for (const auto& cmd : ctrl_sub.take_all()) {
        if (cmd.value.force_keyframe) {
          pending_idr = true;
        }
        if (cmd.value.target_bitrate_kbps > 0) {
          const unsigned clamped = std::clamp(
              cmd.value.target_bitrate_kbps, opt.min_bitrate_kbps, opt.max_bitrate_kbps);
          if (clamped != current_bitrate_kbps) {
            current_bitrate_kbps = clamped;
            if (backend) {
              backend->set_bitrate_kbps(current_bitrate_kbps);
            }
          }
        }
      }

      const bool has_sub = opt.always_encode || h264_pub.has_matching_subscribers();
      if (!has_sub) {
        had_subscriber = false;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        last_fresh = Clock::now();
        continue;
      }
      if (!had_subscriber) {
        had_subscriber = true;
        pending_idr = true;
      }

      const auto now = Clock::now();
      if (opt.idle_timeout_ms > 0 &&
          now - last_fresh >= std::chrono::milliseconds(opt.idle_timeout_ms)) {
        throw std::runtime_error("lingtu_video_enc timed out waiting for fresh SHM frames");
      }

      if (now < next_tick) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }

      const auto read_start = Clock::now();
      const auto wall_ns = shm::unixTimeNs();
      if (!reader.readLatest(frame, wall_ns, max_age_ns)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      last_fresh = Clock::now();

      std::uint32_t out_w = 0;
      std::uint32_t out_h = 0;
      int applied_rotate = 0;
      const std::uint8_t* nv12_ptr = prepare_nv12_frame(
          frame, opt.rotate_deg, packed_scratch, nv12_scratch, out_w, out_h, applied_rotate);

      if (!backend || frame.source_generation != generation || out_w != enc_w || out_h != enc_h) {
        if (backend) {
          backend->close();
          backend.reset();
        }
        backend = open_backend_with_fallback(
            opt.encoder, out_w, out_h, opt.fps, current_bitrate_kbps);
        generation = frame.source_generation;
        enc_w = out_w;
        enc_h = out_h;
        pending_idr = true;

        std::ostringstream ev;
        ev << "{\"event\":\"stream\",\"source_generation\":" << generation
           << ",\"width\":" << enc_w << ",\"height\":" << enc_h
           << ",\"encoding\":\"" << json_escape(frame.encoding)
           << "\",\"upright\":" << ((frame.upright() || applied_rotate != 0) ? "true" : "false")
           << ",\"encoder\":\"" << json_escape(backend->name()) << "\"}";
        emit_json(ev.str());
      }

      const auto encode_wall_ns = shm::unixTimeNs();
      if (encode_wall_ns > frame.timestamp_ns && encode_wall_ns - frame.timestamp_ns > max_age_ns) {
        ++dropped_stale;
        next_tick = read_start + interval;
        continue;
      }

      const std::uint64_t pts_us = frame.timestamp_ns / 1000ULL;
      au.annexb.clear();
      au.is_keyframe = false;
      if (!backend->encode_nv12(nv12_ptr, enc_w, enc_h, pts_us, pending_idr, au)) {
        next_tick = read_start + interval;
        continue;
      }
      if (au.annexb.empty()) {
        next_tick = read_start + interval;
        continue;
      }
      if (au.is_keyframe) {
        pending_idr = false;
        ++encoded_keyframes;
      } else if (pending_idr && video::annexb_contains_idr(au.annexb.data(), au.annexb.size())) {
        au.is_keyframe = true;
        pending_idr = false;
        ++encoded_keyframes;
      }

      lingtu::msg::EncodedVideoFrame msg;
      msg.header.stamp.sec = static_cast<std::int32_t>(frame.timestamp_ns / 1000000000ULL);
      msg.header.stamp.nanosec = static_cast<std::uint32_t>(frame.timestamp_ns % 1000000000ULL);
      msg.header.frame_id = frame.frame_id.empty() ? "camera_color" : frame.frame_id;
      msg.codec = "h264";
      msg.width = enc_w;
      msg.height = enc_h;
      msg.sequence = frame.sequence;
      msg.generation = frame.source_generation;
      msg.pts_us = pts_us;
      msg.is_keyframe = au.is_keyframe;
      msg.upright = frame.upright() || (applied_rotate != 0);
      msg.bitrate_kbps = current_bitrate_kbps;
      msg.encoder = backend->name();
      encoded_bytes += au.annexb.size();
      msg.data = std::move(au.annexb);

      (void)h264_pub.publish_ts(msg, frame.timestamp_ns);
      ++encoded_frames;

      if (now >= next_metrics) {
        std::ostringstream ev;
        ev << "{\"event\":\"metrics\",\"source_generation\":" << generation
           << ",\"encoded_frames\":" << encoded_frames
           << ",\"keyframes\":" << encoded_keyframes
           << ",\"bytes\":" << encoded_bytes
           << ",\"dropped_stale\":" << dropped_stale
           << ",\"bitrate_kbps\":" << current_bitrate_kbps
           << ",\"encoder\":\"" << json_escape(backend->name()) << "\"}";
        emit_json(ev.str());
        next_metrics = now + std::chrono::milliseconds(opt.metrics_interval_ms);
      }

      next_tick = read_start + interval;
    }

    if (backend) {
      backend->close();
    }
    emit_json("{\"event\":\"stopped\"}");
    return 0;
  } catch (const std::exception& err) {
    std::cerr << "lingtu_video_enc stopped: " << err.what() << '\n';
    return 1;
  }
}

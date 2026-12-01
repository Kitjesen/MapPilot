#include <lingtu/settings.hpp>

#include <fcntl.h>
#include <limits.h>
#include <signal.h>
#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile sig_atomic_t stopping = 0;
void handle_stop(int) { stopping = 1; }

struct SupervisorOptions {
  std::string color_shm{lingtu::settings::camera::camera::shm::color};
  std::string listen{lingtu::settings::camera::camera::video::listen};
  std::string stun_server{lingtu::settings::camera::camera::video::stun_server};
  std::string encoder{"auto"};
  std::string fps{std::to_string(lingtu::settings::camera::camera::video::fps)};
  std::string min_bitrate{std::to_string(lingtu::settings::camera::camera::video::min_bitrate)};
  std::string start_bitrate{std::to_string(lingtu::settings::camera::camera::video::start_bitrate)};
  std::string max_bitrate{std::to_string(lingtu::settings::camera::camera::video::max_bitrate)};
  std::string max_age_ms{std::to_string(lingtu::settings::camera::camera::video::max_age_ms)};
  std::string idle_timeout_ms{std::to_string(lingtu::settings::camera::camera::video::idle_timeout_ms)};
  std::string metrics_interval_ms{
      std::to_string(lingtu::settings::camera::camera::video::metrics_interval_ms)};
  std::string metrics_file{lingtu::settings::camera::camera::video::metrics_file};
  std::string status_file{"/dev/shm/lingtu/video_status.json"};
  std::string rotate{"0"};
  std::string domain_id;
  std::string udp_ips;
  std::string public_ip;
  std::string udp_port;
  std::string whep_bin;
  std::string enc_bin;
};

std::string env_str(const char* name, const std::string& fallback = {}) {
  const char* val = std::getenv(name);
  return (val && *val) ? std::string(val) : fallback;
}

void print_usage() {
  std::cout << "lingtu_camera_webrtc: native str0m+Zenoh WebRTC supervisor (zero GStreamer)\n"
               "  --color-shm NAME           POSIX color SHM name\n"
               "  --listen URI               HTTP WHEP listen URL or host:port\n"
               "  --stun-server URI          accepted for CLI compatibility (str0m uses host ICE)\n"
               "  --encoder BACKEND          auto|hobot|v4l2|x264|synthetic\n"
               "  --fps N                    encoder target fps\n"
               "  --min-bitrate BPS          min adaptive bitrate\n"
               "  --start-bitrate BPS        initial bitrate\n"
               "  --max-bitrate BPS          max adaptive bitrate\n"
               "  --max-age-ms N             max SHM frame age\n"
               "  --idle-timeout-ms N        encoder SHM idle timeout (0 = disabled)\n"
               "  --metrics FILE             encoder metrics JSONL path\n"
               "  --metrics-interval-ms N    metrics cadence in ms\n"
               "  --status-file FILE         atomic service status JSON path\n"
               "  --rotate DEG               fallback rotation when SHM frame is not upright\n"
               "  --domain-id N              Zenoh domain id\n"
               "  --udp-ips CSV              explicit ICE UDP bind IPs for str0m\n"
               "  --public-ip IP             optional NAT/public ICE candidate IP\n"
               "  --udp-port PORT            preferred ICE UDP port\n"
               "  --whep-bin PATH            override lingtu_whep executable\n"
               "  --enc-bin PATH             override lingtu_video_enc executable\n";
}

SupervisorOptions parse_args(int argc, char** argv) {
  SupervisorOptions opt;
  opt.color_shm = env_str("LINGTU_VIDEO_COLOR_SHM", opt.color_shm);
  opt.listen = env_str("LINGTU_VIDEO_LISTEN", opt.listen);
  opt.encoder = env_str("LINGTU_VIDEO_ENCODER", opt.encoder);
  opt.status_file = env_str("LINGTU_VIDEO_STATUS_FILE", opt.status_file);
  opt.metrics_file = env_str("LINGTU_VIDEO_METRICS_FILE", opt.metrics_file);
  opt.rotate = env_str("LINGTU_VIDEO_ROTATE", opt.rotate);
  opt.domain_id = env_str("LINGTU_DDS_DOMAIN_ID");
  opt.udp_ips = env_str("LINGTU_WEBRTC_UDP_IPS");
  opt.public_ip = env_str("LINGTU_WEBRTC_PUBLIC_IP");
  opt.udp_port = env_str("LINGTU_VIDEO_UDP_PORT");
  opt.whep_bin = env_str("LINGTU_WHEP_BIN");
  opt.enc_bin = env_str("LINGTU_VIDEO_ENC_BIN");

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
    else if (key == "--listen") opt.listen = val;
    else if (key == "--stun-server") opt.stun_server = val;
    else if (key == "--encoder") { if (!val.empty()) opt.encoder = val; }
    else if (key == "--fps") opt.fps = val;
    else if (key == "--min-bitrate") opt.min_bitrate = val;
    else if (key == "--start-bitrate") opt.start_bitrate = val;
    else if (key == "--max-bitrate") opt.max_bitrate = val;
    else if (key == "--max-age-ms") opt.max_age_ms = val;
    else if (key == "--idle-timeout-ms") opt.idle_timeout_ms = val;
    else if (key == "--metrics") opt.metrics_file = val;
    else if (key == "--metrics-interval-ms") opt.metrics_interval_ms = val;
    else if (key == "--status-file") opt.status_file = val;
    else if (key == "--rotate") opt.rotate = val;
    else if (key == "--domain-id") opt.domain_id = val;
    else if (key == "--udp-ips") opt.udp_ips = val;
    else if (key == "--public-ip") opt.public_ip = val;
    else if (key == "--udp-port") opt.udp_port = val;
    else if (key == "--whep-bin") opt.whep_bin = val;
    else if (key == "--enc-bin") opt.enc_bin = val;
    else throw std::invalid_argument("unknown option: " + key);
  }
  return opt;
}

std::filesystem::path self_dir() {
  char buf[PATH_MAX];
  const ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
  if (n > 0) {
    buf[n] = '\0';
    return std::filesystem::path(buf).parent_path();
  }
  return std::filesystem::current_path();
}

std::string resolve_executable(const std::string& explicit_path, const char* binary_name) {
  namespace fs = std::filesystem;
  if (!explicit_path.empty()) {
    return explicit_path;
  }
  const fs::path exe_dir = self_dir();
  const fs::path sibling = exe_dir / binary_name;
  if (::access(sibling.c_str(), X_OK) == 0) {
    return sibling.string();
  }
  const fs::path cargo_rel = exe_dir / ".." / "cargo-target" / "release" / binary_name;
  if (::access(cargo_rel.c_str(), X_OK) == 0) {
    return fs::weakly_canonical(cargo_rel).string();
  }
  return binary_name;
}

pid_t spawn_child(const std::string& executable, const std::vector<std::string>& args) {
  std::vector<char*> c_args;
  c_args.reserve(args.size() + 2);
  c_args.push_back(const_cast<char*>(executable.c_str()));
  for (const auto& arg : args) {
    c_args.push_back(const_cast<char*>(arg.c_str()));
  }
  c_args.push_back(nullptr);

  const pid_t pid = ::fork();
  if (pid < 0) {
    throw std::runtime_error(
        std::string("fork(") + executable + ") failed: " + std::strerror(errno));
  }
  if (pid == 0) {
    ::prctl(PR_SET_PDEATHSIG, SIGTERM);
    if (::getppid() == 1) {
      ::_exit(1);
    }
    ::execvp(executable.c_str(), c_args.data());
    std::cerr << "lingtu_camera_webrtc: execvp(" << executable
              << ") failed: " << std::strerror(errno) << '\n';
    ::_exit(127);
  }
  return pid;
}

void terminate_child(pid_t& pid, int sig) noexcept {
  if (pid > 0) {
    ::kill(pid, sig);
  }
}

void wait_or_kill_children(pid_t& whep_pid, pid_t& enc_pid, int grace_ms) noexcept {
  terminate_child(enc_pid, SIGTERM);
  terminate_child(whep_pid, SIGTERM);

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(grace_ms);
  while ((whep_pid > 0 || enc_pid > 0) && std::chrono::steady_clock::now() < deadline) {
    int status = 0;
    if (whep_pid > 0 && ::waitpid(whep_pid, &status, WNOHANG) == whep_pid) {
      whep_pid = -1;
    }
    if (enc_pid > 0 && ::waitpid(enc_pid, &status, WNOHANG) == enc_pid) {
      enc_pid = -1;
    }
    if (whep_pid > 0 || enc_pid > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  terminate_child(enc_pid, SIGKILL);
  terminate_child(whep_pid, SIGKILL);
  int status = 0;
  if (whep_pid > 0) (void)::waitpid(whep_pid, &status, 0);
  if (enc_pid > 0) (void)::waitpid(enc_pid, &status, 0);
  whep_pid = -1;
  enc_pid = -1;
}

std::string exit_reason(int status) {
  if (WIFEXITED(status)) {
    return "exit code " + std::to_string(WEXITSTATUS(status));
  }
  if (WIFSIGNALED(status)) {
    return "signal " + std::to_string(WTERMSIG(status));
  }
  return "unknown status";
}

}  // namespace

int main(int argc, char** argv) {
  struct sigaction act {};
  act.sa_handler = handle_stop;
  sigemptyset(&act.sa_mask);
  sigaction(SIGINT, &act, nullptr);
  sigaction(SIGTERM, &act, nullptr);

  pid_t whep_pid = -1;
  pid_t enc_pid = -1;
  try {
    const SupervisorOptions opt = parse_args(argc, argv);
    const std::string whep_exe = resolve_executable(opt.whep_bin, "lingtu_whep");
    const std::string enc_exe = resolve_executable(opt.enc_bin, "lingtu_video_enc");

    unsigned bitrate_kbps = 2000u;
    try {
      const unsigned long raw_bps = std::stoul(opt.start_bitrate);
      bitrate_kbps = raw_bps > 50000ul ? static_cast<unsigned>(raw_bps / 1000ul)
                                       : static_cast<unsigned>(raw_bps);
    } catch (...) {
      bitrate_kbps = 2000u;
    }

    std::vector<std::string> whep_args{
        "--listen", opt.listen,
        "--status-file", opt.status_file,
        "--bitrate-kbps", std::to_string(bitrate_kbps),
    };
    if (!opt.domain_id.empty()) {
      whep_args.push_back("--domain-id");
      whep_args.push_back(opt.domain_id);
    }
    if (!opt.udp_ips.empty()) {
      whep_args.push_back("--udp-ips");
      whep_args.push_back(opt.udp_ips);
    }
    if (!opt.public_ip.empty()) {
      whep_args.push_back("--public-ip");
      whep_args.push_back(opt.public_ip);
    }
    if (!opt.udp_port.empty()) {
      whep_args.push_back("--udp-port");
      whep_args.push_back(opt.udp_port);
    }

    std::vector<std::string> enc_args{
        "--color-shm", opt.color_shm,
        "--encoder", opt.encoder,
        "--fps", opt.fps,
        "--min-bitrate", opt.min_bitrate,
        "--start-bitrate", opt.start_bitrate,
        "--max-bitrate", opt.max_bitrate,
        "--max-age-ms", opt.max_age_ms,
        "--idle-timeout-ms", opt.idle_timeout_ms,
        "--metrics-interval-ms", opt.metrics_interval_ms,
        "--rotate", opt.rotate,
    };
    if (!opt.metrics_file.empty()) {
      enc_args.push_back("--metrics");
      enc_args.push_back(opt.metrics_file);
    }
    if (!opt.domain_id.empty()) {
      enc_args.push_back("--domain-id");
      enc_args.push_back(opt.domain_id);
    }

    std::cerr << "lingtu_camera_webrtc: launching whep=" << whep_exe
              << " enc=" << enc_exe << " listen=" << opt.listen
              << " encoder=" << opt.encoder << '\n';

    whep_pid = spawn_child(whep_exe, whep_args);
    enc_pid = spawn_child(enc_exe, enc_args);

    while (!stopping) {
      int status = 0;
      const pid_t dead_whep = ::waitpid(whep_pid, &status, WNOHANG);
      if (dead_whep == whep_pid) {
        whep_pid = -1;
        std::cerr << "lingtu_camera_webrtc: lingtu_whep exited unexpectedly ("
                  << exit_reason(status) << ")\n";
        wait_or_kill_children(whep_pid, enc_pid, 2000);
        return 1;
      }
      const pid_t dead_enc = ::waitpid(enc_pid, &status, WNOHANG);
      if (dead_enc == enc_pid) {
        enc_pid = -1;
        std::cerr << "lingtu_camera_webrtc: lingtu_video_enc exited unexpectedly ("
                  << exit_reason(status) << ")\n";
        wait_or_kill_children(whep_pid, enc_pid, 2000);
        return 1;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    wait_or_kill_children(whep_pid, enc_pid, 3000);
    return 0;
  } catch (const std::exception& err) {
    std::cerr << "lingtu_camera_webrtc error: " << err.what() << '\n';
    wait_or_kill_children(whep_pid, enc_pid, 2000);
    return 1;
  }
}

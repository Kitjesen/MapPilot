#include "config.hpp"

#include "lingtu_motion_core.h"

#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>

namespace lingtu::driver {
namespace {

const char* lookupEnv(const char* name, void*) {
  return std::getenv(name);
}

std::string toString(LtMotionStr value) {
  return value.ptr && value.len > 0 ? std::string(value.ptr, value.len) : std::string{};
}

}  // namespace

Config loadConfig(int argc, char** argv) {
  std::unique_ptr<LtMotionConfigHandle, decltype(&lt_motion_config_destroy)> handle(
      lt_motion_config_load(
          &lookupEnv,
          nullptr,
          const_cast<const char* const*>(argv),
          argc > 0 ? static_cast<std::size_t>(argc) : 0U),
      &lt_motion_config_destroy);
  if (!handle) {
    throw std::runtime_error(lt_motion_last_error());
  }

  LtMotionConfigView view{};
  if (lt_motion_config_view(handle.get(), &view) != LT_MOTION_OK) {
    throw std::runtime_error(lt_motion_last_error());
  }

  Config cfg;
  cfg.robot = toString(view.robot);
  cfg.domain_id = view.domain_id;
  cfg.network_interface = toString(view.network_interface);
  cfg.host = toString(view.host);
  cfg.port = view.port;
  cfg.brainstem_tls.ca_file = toString(view.tls_ca_file);
  cfg.brainstem_tls.certificate_file = toString(view.tls_cert_file);
  cfg.brainstem_tls.private_key_file = toString(view.tls_key_file);
  cfg.brainstem_tls.server_name = toString(view.tls_server_name);
  cfg.stairs_up_profile = toString(view.stairs_up_profile);
  cfg.stairs_down_profile = toString(view.stairs_down_profile);
  cfg.limits.max_linear_mps = view.limits.max_linear_mps;
  cfg.limits.max_angular_rps = view.limits.max_angular_rps;
  cfg.limits.command_timeout = std::chrono::milliseconds(view.limits.command_timeout_ns / 1000000);
  cfg.tilt_limit_deg = view.tilt_limit_deg;
  cfg.poll_hz = view.poll_hz;
  cfg.rpc_timeout = std::chrono::milliseconds(view.rpc_timeout_ms);
  cfg.reconnect_delay = std::chrono::milliseconds(view.reconnect_delay_ms);
  cfg.status_file = toString(view.status_file);
  cfg.help = view.help != 0U;
  return cfg;
}

const char* usage() noexcept {
  return lt_motion_config_usage();
}

}  // namespace lingtu::driver

#include "input/gate.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace lingtu::nav::endpoint {
namespace {

std::string_view jsonValue(std::string_view json, std::string_view key) {
  const auto object_start = json.find_first_not_of(" \t\r\n");
  if (object_start == std::string_view::npos || json[object_start] != '{') {
    return {};
  }

  int depth = 0;
  for (std::size_t i = object_start; i < json.size(); ++i) {
    const char ch = json[i];
    if (ch == '{' || ch == '[') {
      ++depth;
      continue;
    }
    if (ch == '}' || ch == ']') {
      --depth;
      continue;
    }
    if (ch != '"') {
      continue;
    }

    const std::size_t text_start = i + 1;
    bool escaped = false;
    for (++i; i < json.size(); ++i) {
      if (escaped) {
        escaped = false;
      } else if (json[i] == '\\') {
        escaped = true;
      } else if (json[i] == '"') {
        break;
      }
    }
    if (i >= json.size() || depth != 1 || json.substr(text_start, i - text_start) != key) {
      continue;
    }
    const auto colon_pos = json.find_first_not_of(" \t\r\n", i + 1);
    if (colon_pos == std::string_view::npos || json[colon_pos] != ':') {
      continue;
    }
    const auto value_pos = json.find_first_not_of(" \t\r\n", colon_pos + 1);
    if (value_pos != std::string_view::npos) {
      return json.substr(value_pos);
    }
  }
  return {};
}

bool parseString(std::string_view json, std::string_view key, std::string &out) {
  const std::string_view value = jsonValue(json, key);
  if (value.size() < 2 || value.front() != '"') {
    return false;
  }
  const auto end = value.find('"', 1);
  if (end == std::string_view::npos) {
    return false;
  }
  out.assign(value.substr(1, end - 1));
  return true;
}

bool parsePositiveFiniteDouble(std::string_view json, std::string_view key, double &out) {
  const std::string_view value = jsonValue(json, key);
  if (value.empty()) {
    return false;
  }
  const std::string owned(value);
  char *end = nullptr;
  errno = 0;
  const double parsed = std::strtod(owned.c_str(), &end);
  if (end == owned.c_str() || errno == ERANGE || !std::isfinite(parsed) || parsed <= 0.0) {
    return false;
  }
  out = parsed;
  return true;
}

}  // namespace

SourceStampDecision classifySourceOrder(double previous_stamp_s, double incoming_stamp_s,
                                        double clock_rebase_threshold_s) {
  if (!std::isfinite(incoming_stamp_s) || incoming_stamp_s <= 0.0) {
    return SourceStampDecision::kReject;
  }
  if (previous_stamp_s <= 0.0 || incoming_stamp_s + 1e-9 >= previous_stamp_s) {
    return SourceStampDecision::kAccept;
  }
  const double rollback_s = previous_stamp_s - incoming_stamp_s;
  return rollback_s > std::max(0.0, clock_rebase_threshold_s)
             ? SourceStampDecision::kClockRebase
             : SourceStampDecision::kReject;
}

bool isHealthyLocalizationState(std::string_view state) {
  std::string normalized(state);
  std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
  return normalized == "TRACKING" || normalized == "LOCKED" || normalized == "RECOVERED" ||
         normalized == "OK";
}

bool isCatastrophicLocalizationReason(std::string_view reason) {
  std::string normalized(reason);
  std::transform(normalized.begin(), normalized.end(), normalized.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return normalized == "ltlio_state_nonfinite" ||
         normalized == "ltlio_velocity_out_of_bounds" ||
         normalized.find("catastrophic") != std::string::npos;
}

LocalizationHealthSample decodeLocalizationHealth(std::string_view json) {
  LocalizationHealthSample out;
  if (!parseString(json, "state", out.state)) {
    out.error = "localization_health_state_missing";
    return out;
  }
  if (!parsePositiveFiniteDouble(json, "ts", out.stamp_s)) {
    out.error = "localization_health_timestamp_missing";
    return out;
  }
  (void)parseString(json, "reason", out.reason);
  out.valid = true;
  out.healthy =
      isHealthyLocalizationState(out.state) && !isCatastrophicLocalizationReason(out.reason);
  return out;
}

InputGate::InputGate(InputGateConfig config) {
  configure(config);
}

void InputGate::configure(InputGateConfig config) {
  config_ = config;
  config_.odom_max_age_s = std::max(0.0, config_.odom_max_age_s);
  config_.tf_max_age_s = std::max(0.0, config_.tf_max_age_s);
  config_.cloud_max_age_s = std::max(0.0, config_.cloud_max_age_s);
  config_.traversability_max_age_s = std::max(0.0, config_.traversability_max_age_s);
  config_.local_collision_max_age_s = std::max(0.0, config_.local_collision_max_age_s);
  config_.localization_health_max_age_s = std::max(0.0, config_.localization_health_max_age_s);
  config_.driver_control_max_age_s = std::max(0.0, config_.driver_control_max_age_s);
}

InputGateState InputGate::evaluate(const InputSnapshot &inputs) {
  InputGateState state;
  state.odom_age_s = config_.require_odom
                         ? age(inputs.now_s, receiveOrSource(inputs.odom_receive_s,
                                                             inputs.odom_stamp_s))
                         : -1.0;
  state.tf_age_s = config_.require_odom && inputs.odom_requires_tf
                       ? age(inputs.now_s,
                             receiveOrSource(inputs.tf_receive_s, inputs.tf_stamp_s))
                       : -1.0;
  state.cloud_age_s = config_.require_cloud
                          ? age(inputs.now_s, receiveOrSource(inputs.cloud_receive_s,
                                                              inputs.cloud_stamp_s))
                          : -1.0;
  state.traversability_age_s =
      config_.require_traversability
          ? age(inputs.now_s, receiveOrSource(inputs.traversability_receive_s,
                                              inputs.traversability_stamp_s))
          : -1.0;
  state.local_collision_age_s =
      config_.require_local_collision
          ? age(inputs.now_s, receiveOrSource(inputs.local_collision_receive_s,
                                              inputs.local_collision_stamp_s))
          : -1.0;
  state.localization_health_age_s =
      config_.require_localization_health
          ? age(inputs.now_s, receiveOrSource(inputs.localization_health_receive_s,
                                              inputs.localization_health_stamp_s))
          : -1.0;
  state.driver_control_age_s =
      inputs.driver_control_stamp_s > 0.0
          ? age(inputs.now_s, receiveOrSource(inputs.driver_control_receive_s,
                                              inputs.driver_control_stamp_s))
          : -1.0;
  state.localization_healthy = inputs.localization_healthy;
  state.localization_state = inputs.localization_state;
  state.localization_reason = inputs.localization_reason;
  state.driver_control_ready = inputs.driver_control_ready;
  state.driver_control_reason = inputs.driver_control_reason;
  state.driver_control_fresh = inputs.driver_control_stamp_s > 0.0 &&
      std::isfinite(state.driver_control_age_s) &&
      (config_.driver_control_max_age_s <= 0.0 ||
       state.driver_control_age_s <= config_.driver_control_max_age_s);
  const bool current_localization_health = config_.require_localization_health &&
      inputs.localization_health_stamp_s > 0.0 &&
      (config_.localization_health_max_age_s <= 0.0 ||
       state.localization_health_age_s <= config_.localization_health_max_age_s);
  std::string localization_state = inputs.localization_state;
  std::transform(localization_state.begin(), localization_state.end(), localization_state.begin(),
                 [](unsigned char c) { return static_cast<char>(std::toupper(c)); });

  // Stream-driven admission: a recent pose and a recent collision map. Clock
  // skew between processes is not a stop condition; a lost localizer is.
  std::string stop_reason;
  if (!std::isfinite(inputs.now_s) || inputs.now_s <= 0.0) {
    stop_reason = "input_clock_invalid";
  } else if (config_.require_odom && inputs.odom_stamp_s <= 0.0) {
    stop_reason = "odom_missing";
  } else if (config_.require_odom && config_.odom_max_age_s > 0.0 &&
             state.odom_age_s > config_.odom_max_age_s) {
    stop_reason = "odom_stale";
  } else if (config_.require_odom && inputs.odom_requires_tf && inputs.tf_stamp_s <= 0.0) {
    stop_reason = "tf_missing";
  } else if (config_.require_odom && inputs.odom_requires_tf && config_.tf_max_age_s > 0.0 &&
             state.tf_age_s > config_.tf_max_age_s) {
    stop_reason = "tf_stale";
  } else if (config_.require_cloud && inputs.cloud_stamp_s <= 0.0) {
    stop_reason = "cloud_missing";
  } else if (config_.require_cloud && config_.cloud_max_age_s > 0.0 &&
             state.cloud_age_s > config_.cloud_max_age_s) {
    stop_reason = "cloud_stale";
  } else if (config_.require_traversability && inputs.traversability_stamp_s <= 0.0) {
    stop_reason = "traversability_missing";
  } else if (config_.require_traversability && config_.traversability_max_age_s > 0.0 &&
             state.traversability_age_s > config_.traversability_max_age_s) {
    stop_reason = "traversability_stale";
  } else if (current_localization_health &&
             isCatastrophicLocalizationReason(inputs.localization_reason)) {
    stop_reason = "localization_catastrophic";
  } else if (current_localization_health && localization_state == "LOST") {
    stop_reason = "localization_not_tracking";
  } else if (config_.require_local_collision && inputs.local_collision_stamp_s <= 0.0) {
    stop_reason = "local_collision_missing";
  } else if (config_.require_local_collision && config_.local_collision_max_age_s > 0.0 &&
             state.local_collision_age_s > config_.local_collision_max_age_s) {
    stop_reason = "collision_stale";
  }

  if (!stop_reason.empty()) {
    state.reason = stop_reason;
    return state;
  }

  state.ready = true;
  state.reason = "ready";
  return state;
}

double InputGate::age(double now_s, double last_s) {
  return last_s <= 0.0 ? std::numeric_limits<double>::infinity() : std::max(0.0, now_s - last_s);
}

double InputGate::receiveOrSource(double receive_s, double source_s) {
  return std::isfinite(receive_s) && receive_s > 0.0 ? receive_s : source_s;
}

}  // namespace lingtu::nav::endpoint

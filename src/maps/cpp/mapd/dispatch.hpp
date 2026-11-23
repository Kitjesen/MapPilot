#pragma once

#include <functional>
#include <string>

namespace lingtu::maps {
class MapsServiceCore;
}

namespace lingtu::maps::mapd {
class SaveCoordinator;
}

namespace lingtu::maps::mapd::query {

struct DispatchResult {
  bool ok{false};
  std::string json;
};

using ActivationHandler = std::function<std::string(
    const std::string &operation,
    const std::string &map_id,
    const std::string &caller,
    const std::string &reason)>;

DispatchResult DispatchServiceJson(MapsServiceCore &service,
                                   mapd::SaveCoordinator *save_coordinator,
                                   const std::string &request_json,
                                   const ActivationHandler &activation_handler = {});

inline DispatchResult DispatchServiceJson(MapsServiceCore &service,
                                          const std::string &request_json) {
  return DispatchServiceJson(service, nullptr, request_json);
}

}  // namespace lingtu::maps::mapd::query

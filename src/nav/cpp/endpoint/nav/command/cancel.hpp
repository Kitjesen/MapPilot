#pragma once

#include <string>

namespace lingtu::nav::endpoint {

struct GoalCancelRequest {
  std::string task_id;
  std::string cancel_request_id;
  std::string reason;
  double steady_now_s{0.0};
};

}  // namespace lingtu::nav::endpoint

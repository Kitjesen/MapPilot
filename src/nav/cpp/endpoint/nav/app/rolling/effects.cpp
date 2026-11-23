#include "app/rolling/effects.hpp"

#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>

namespace lingtu::nav::endpoint {

RollingSegmentEffectCoordinator::RollingSegmentEffectCoordinator(
    RollingSegmentEffectActions actions)
    : actions_(std::move(actions)) {
  validateActions();
}

bool RollingSegmentEffectCoordinator::apply(const RollingSegmentStepResult &step_result) {
  bool motion_effects_ok = true;
  for (const auto &effect : step_result.effects) {
    bool abort_batch = false;
    std::visit(
        [&](const auto &value) {
          using Effect = std::decay_t<decltype(value)>;
          if constexpr (std::is_same_v<Effect, RollingSegmentActivateAuthorityEffect>) {
            if (!actions_.activate_authority()) {
              motion_effects_ok = false;
              abort_batch = true;
            }
          } else if constexpr (std::is_same_v<Effect, RollingSegmentInstallPathEffect>) {
            actions_.install_path(value);
          } else if constexpr (std::is_same_v<Effect, RollingSegmentPublishPathEffect>) {
            actions_.publish_path(value);
          } else if constexpr (std::is_same_v<Effect, RollingSegmentAckEffect>) {
            (void)actions_.publish_ack(value.ack);
          } else if constexpr (std::is_same_v<Effect, RollingSegmentStatusEffect>) {
            (void)actions_.publish_status(value.status);
          } else if constexpr (std::is_same_v<Effect, RollingSegmentStopAuthorityEffect>) {
            actions_.stop_authority();
          } else if constexpr (std::is_same_v<Effect, RollingSegmentClearMotionEffect>) {
            motion_effects_ok = actions_.clear_motion(value.reason) && motion_effects_ok;
          }
        },
        effect);
    if (abort_batch) {
      break;
    }
  }
  return motion_effects_ok;
}

void RollingSegmentEffectCoordinator::validateActions() const {
  if (!actions_.activate_authority || !actions_.install_path || !actions_.publish_path ||
      !actions_.publish_ack || !actions_.publish_status || !actions_.stop_authority ||
      !actions_.clear_motion) {
    throw std::invalid_argument("rolling segment effect coordinator actions are incomplete");
  }
}

}  // namespace lingtu::nav::endpoint

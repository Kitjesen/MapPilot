#include "go2_bridge.h"

#include <cstddef>
#include <functional>
#include <memory>
#include <string>

#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/go2/obstacles_avoid/obstacles_avoid_client.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

namespace {

using SportState = unitree_go::msg::dds_::SportModeState_;
using SportSubscriber = unitree::robot::ChannelSubscriber<SportState>;
using LowState = unitree_go::msg::dds_::LowState_;
using LowSubscriber = unitree::robot::ChannelSubscriber<LowState>;

constexpr char kSportStateTopic[] = "rt/sportmodestate";
constexpr char kLowStateTopic[] = "rt/lowstate";

}  // namespace

struct LtGo2Bridge {
  void *ctx{nullptr};
  LtGo2SportCb on_sport{nullptr};
  LtGo2LowCb on_low{nullptr};
  std::unique_ptr<unitree::robot::go2::SportClient> client;
  std::unique_ptr<unitree::robot::go2::ObstaclesAvoidClient> avoidance;
  std::unique_ptr<SportSubscriber> sport_sub;
  std::unique_ptr<LowSubscriber> low_sub;

  void handleSport(const void *message) {
    if (message == nullptr || on_sport == nullptr) return;
    const auto &state = *static_cast<const SportState *>(message);
    LtGo2SportSample sample{};
    sample.error_code = state.error_code();
    sample.mode = state.mode();
    const auto &pos = state.position();
    const auto &vel = state.velocity();
    const auto &rpy = state.imu_state().rpy();
    for (std::size_t i = 0; i < 3; ++i) {
      sample.position[i] = pos[i];
      sample.velocity[i] = vel[i];
    }
    sample.yaw_speed = state.yaw_speed();
    sample.body_height = state.body_height();
    sample.roll = rpy[0];
    sample.pitch = rpy[1];
    on_sport(ctx, &sample);
  }

  void handleLow(const void *message) {
    if (message == nullptr || on_low == nullptr) return;
    const auto &state = *static_cast<const LowState *>(message);
    LtGo2LowSample sample{};
    sample.tick = state.tick();
    const auto &motors = state.motor_state();
    float max_temp = -1000.0f;
    for (std::size_t i = 0; i < 12; ++i) {
      sample.q[i] = motors[i].q();
      sample.dq[i] = motors[i].dq();
      sample.tau_est[i] = motors[i].tau_est();
      const float temp = static_cast<float>(motors[i].temperature());
      if (temp > max_temp) {
        max_temp = temp;
      }
    }
    sample.battery_soc_pct = static_cast<float>(state.bms_state().soc());
    sample.battery_voltage_v = state.power_v();
    sample.battery_current_a = state.power_a();
    sample.max_motor_temp_c = max_temp;
    sample.bms_valid = 1;
    on_low(ctx, &sample);
  }
};

extern "C" {

LtGo2Bridge *lt_go2_bridge_create(
    const char *network_interface,
    float rpc_timeout_s,
    void *ctx,
    LtGo2SportCb on_sport,
    LtGo2LowCb on_low) {
  if (network_interface == nullptr || network_interface[0] == '\0') {
    return nullptr;
  }
  try {
    unitree::robot::ChannelFactory::Instance()->Init(0, std::string(network_interface));
    auto bridge = std::make_unique<LtGo2Bridge>();
    bridge->ctx = ctx;
    bridge->on_sport = on_sport;
    bridge->on_low = on_low;

    bridge->client = std::make_unique<unitree::robot::go2::SportClient>();
    bridge->client->SetTimeout(rpc_timeout_s);
    bridge->client->Init();

    bridge->avoidance = std::make_unique<unitree::robot::go2::ObstaclesAvoidClient>();
    bridge->avoidance->SetTimeout(rpc_timeout_s);
    bridge->avoidance->Init();

    auto *raw = bridge.get();
    bridge->sport_sub = std::make_unique<SportSubscriber>(kSportStateTopic);
    bridge->sport_sub->InitChannel(
        std::bind(&LtGo2Bridge::handleSport, raw, std::placeholders::_1), 1);

    bridge->low_sub = std::make_unique<LowSubscriber>(kLowStateTopic);
    bridge->low_sub->InitChannel(
        std::bind(&LtGo2Bridge::handleLow, raw, std::placeholders::_1), 1);

    return bridge.release();
  } catch (...) {
    return nullptr;
  }
}

void lt_go2_bridge_destroy(LtGo2Bridge *handle) {
  if (handle == nullptr) return;
  try {
    handle->low_sub.reset();
    handle->sport_sub.reset();
    handle->avoidance.reset();
    handle->client.reset();
    delete handle;
    unitree::robot::ChannelFactory::Instance()->Release();
  } catch (...) {}
}

int32_t lt_go2_stop_move(LtGo2Bridge *handle) {
  if (handle == nullptr || !handle->client) return -1;
  try {
    return static_cast<int32_t>(handle->client->StopMove());
  } catch (...) {
    return -1;
  }
}

int32_t lt_go2_move(LtGo2Bridge *handle, float vx, float vy, float wz) {
  if (handle == nullptr || !handle->client) return -1;
  try {
    return static_cast<int32_t>(handle->client->Move(vx, vy, wz));
  } catch (...) {
    return -1;
  }
}

int32_t lt_go2_stand_up(LtGo2Bridge *handle) {
  if (handle == nullptr || !handle->client) return -1;
  try {
    return static_cast<int32_t>(handle->client->StandUp());
  } catch (...) {
    return -1;
  }
}

int32_t lt_go2_sit(LtGo2Bridge *handle) {
  if (handle == nullptr || !handle->client) return -1;
  try {
    return static_cast<int32_t>(handle->client->Sit());
  } catch (...) {
    return -1;
  }
}

int32_t lt_go2_recovery_stand(LtGo2Bridge *handle) {
  if (handle == nullptr || !handle->client) return -1;
  try {
    return static_cast<int32_t>(handle->client->RecoveryStand());
  } catch (...) {
    return -1;
  }
}

int32_t lt_go2_damp(LtGo2Bridge *handle) {
  if (handle == nullptr || !handle->client) return -1;
  try {
    return static_cast<int32_t>(handle->client->Damp());
  } catch (...) {
    return -1;
  }
}

int32_t lt_go2_avoid_switch_get(LtGo2Bridge *handle, uint8_t *enabled_out) {
  if (handle == nullptr || !handle->avoidance || enabled_out == nullptr) return -1;
  try {
    bool enabled = true;
    const int rc = handle->avoidance->SwitchGet(enabled);
    *enabled_out = enabled ? 1U : 0U;
    return static_cast<int32_t>(rc);
  } catch (...) {
    return -1;
  }
}

int32_t lt_go2_avoid_switch_set(LtGo2Bridge *handle, uint8_t enabled) {
  if (handle == nullptr || !handle->avoidance) return -1;
  try {
    return static_cast<int32_t>(handle->avoidance->SwitchSet(enabled != 0));
  } catch (...) {
    return -1;
  }
}

}  // extern "C"

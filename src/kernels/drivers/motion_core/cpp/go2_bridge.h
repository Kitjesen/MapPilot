#ifndef LINGTU_MOTION_CORE_GO2_BRIDGE_H
#define LINGTU_MOTION_CORE_GO2_BRIDGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct LtGo2Bridge LtGo2Bridge;

typedef struct LtGo2SportSample {
  uint32_t error_code;
  uint8_t mode;
  uint8_t _pad[3];
  float position[3];
  float velocity[3];
  float yaw_speed;
  float body_height;
  float roll;
  float pitch;
} LtGo2SportSample;

typedef struct LtGo2LowSample {
  uint32_t tick;
  float q[12];
  float dq[12];
  float tau_est[12];
  float battery_soc_pct;
  float battery_voltage_v;
  float battery_current_a;
  float max_motor_temp_c;
  uint8_t bms_valid;
  uint8_t _pad[3];
} LtGo2LowSample;

typedef void (*LtGo2SportCb)(void *ctx, const LtGo2SportSample *sample);
typedef void (*LtGo2LowCb)(void *ctx, const LtGo2LowSample *sample);

LtGo2Bridge *lt_go2_bridge_create(
    const char *network_interface,
    float rpc_timeout_s,
    void *ctx,
    LtGo2SportCb on_sport,
    LtGo2LowCb on_low);

void lt_go2_bridge_destroy(LtGo2Bridge *handle);

int32_t lt_go2_stop_move(LtGo2Bridge *handle);
int32_t lt_go2_move(LtGo2Bridge *handle, float vx, float vy, float wz);
int32_t lt_go2_stand_up(LtGo2Bridge *handle);
int32_t lt_go2_sit(LtGo2Bridge *handle);
int32_t lt_go2_recovery_stand(LtGo2Bridge *handle);
int32_t lt_go2_damp(LtGo2Bridge *handle);
int32_t lt_go2_avoid_switch_get(LtGo2Bridge *handle, uint8_t *enabled_out);
int32_t lt_go2_avoid_switch_set(LtGo2Bridge *handle, uint8_t enabled);

#ifdef __cplusplus
}
#endif

#endif

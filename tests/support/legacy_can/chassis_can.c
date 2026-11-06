/* Offline fixture: historical frame conversion only, never linked into APP_A. */
#include "chassis_can.h"
#include "vehicle_can_config.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static wheel_sample_t wheels;
static float s_dbg_wheel_rpm;
static float s_dbg_speed_mps;
static uint8_t s_dbg_valid;
static uint32_t s_dbg_age_ms;
static uint8_t s_protocol_ok;
static Vehicle_CAN_State snapshot;

static void chassis_can_force_offline(void)
{
  memset(&wheels, 0, sizeof(wheels));
  wheels.state = SENSOR_ERROR;
  s_dbg_wheel_rpm = 0.0f;
  s_dbg_speed_mps = 0.0f;
  s_dbg_valid = 0U;
  s_dbg_age_ms = 0U;
  memset(&snapshot, 0, sizeof(snapshot));
}

static uint8_t chassis_can_wheel_gate_ok(uint32_t now, uint32_t last_speed_ms, uint8_t speed_seen)
{
  if (s_protocol_ok == 0U) {
    return 0U;
  }
  if (speed_seen == 0U) {
    return 0U;
  }
  if (snapshot.sts2_checksum_ok == 0U) {
    return 0U;
  }
  if (snapshot.speed_valid == 0U) {
    return 0U;
  }
  if ((uint32_t)(now - last_speed_ms) > CHASSIS_CAN_TIMEOUT_MS) {
    return 0U;
  }
  if (!isfinite(VEHICLE_WHEEL_RADIUS_M) || !isfinite(VEHICLE_GEAR_RATIO) ||
      (VEHICLE_WHEEL_RADIUS_M <= 0.0f) || (VEHICLE_GEAR_RATIO <= 0.0f)) {
    return 0U;
  }
  return 1U;
}

static float chassis_can_speed_for_circumference(int32_t motor_rpm, float circumference_m, float *wheel_rpm_out)
{
  float wheel_rpm = (float)motor_rpm / VEHICLE_GEAR_RATIO;
  float speed_mps = wheel_rpm * circumference_m / 60.0f;
  if (wheel_rpm_out != 0) {
    *wheel_rpm_out = wheel_rpm;
  }
  return speed_mps;
}

static float chassis_can_speed_from_rpm(int32_t motor_rpm, float *wheel_rpm_out)
{
  return chassis_can_speed_for_circumference(motor_rpm,VEHICLE_WHEEL_CIRCUMFERENCE_M,wheel_rpm_out);
}

uint8_t chassis_can_speed_self_check(void)
{
  float wheel_rpm = 0.0f;
  /* Check conversion using a fixed reference tire, independently of the
   * selected compile-time diameter. Recalibration must not disable CAN. */
  float speed_mps = chassis_can_speed_for_circumference(5000, 2.042035224F, &wheel_rpm);
  float speed_kmh = speed_mps * 3.6f;
  if (!isfinite(wheel_rpm) || !isfinite(speed_mps) || !isfinite(speed_kmh)) return 0U;
  /* Expected: wheel_rpm≈340.136, speed_mps≈11.57616, speed_kmh≈41.67419 (0.650m tire) */
  if (fabsf(wheel_rpm - 340.136f) > 0.05f) {
    return 0U;
  }
  if (fabsf(speed_mps - 11.5761634f) > 0.05f) {
    return 0U;
  }
  if (fabsf(speed_kmh - 41.6741883f) > 0.15f) {
    return 0U;
  }
  return 1U;
}

void legacy_can_fixture_init(void)
{
  chassis_can_force_offline();
  Vehicle_CAN_State_Init();
  s_protocol_ok=Vehicle_CAN_State_ProtocolSelfCheck() && chassis_can_speed_self_check();
}

void chassis_can_poll(uint32_t now)
{
  uint32_t last_speed_ms;
  uint8_t speed_seen;
  float wheel_rpm = 0.0f;
  float speed_mps = 0.0f;

  Vehicle_CAN_State_GetSnapshot(&snapshot);
  last_speed_ms = snapshot.last_speed_ms;
  speed_seen = snapshot.speed_frame_seen;

  if (speed_seen != 0U) {
    s_dbg_age_ms = (uint32_t)(now - last_speed_ms);
  } else {
    s_dbg_age_ms = 0U;
  }

  wheels.left_mps = 0.0F;
  wheels.right_mps = 0.0F;
  wheels.linear_mps = 0.0F;
  wheels.angular_rps = 0.0F;
  wheels.timestamp_ms = last_speed_ms;
  wheels.timing=snapshot.timing;

#if VEHICLE_CAN_SPEED_CONVERT_ENABLE
  {
    int32_t motor_rpm = snapshot.motor_rpm;
    uint8_t gate_ok = chassis_can_wheel_gate_ok(now, last_speed_ms, speed_seen);

    if (gate_ok != 0U) {
      speed_mps = chassis_can_speed_from_rpm(motor_rpm, &wheel_rpm);
      wheels.linear_mps = speed_mps;
      wheels.left_mps = speed_mps;
      wheels.right_mps = speed_mps;
      wheels.timestamp_ms = last_speed_ms;
      wheels.state = SENSOR_ONLINE;
      s_dbg_valid = 1U;
    } else {
      /* Invalid: stop feeding fusion; do not reuse stale speed. */
      wheels.linear_mps = 0.0F;
      wheels.left_mps = 0.0F;
      wheels.right_mps = 0.0F;
      wheels.state = speed_seen && (uint32_t)(now - last_speed_ms) > CHASSIS_CAN_TIMEOUT_MS ? SENSOR_TIMEOUT : SENSOR_ERROR;
      s_dbg_valid = 0U;
      if ((speed_seen != 0U) && (snapshot.sts2_checksum_ok != 0U)) {
        speed_mps = chassis_can_speed_from_rpm(motor_rpm, &wheel_rpm);
      } else {
        wheel_rpm = 0.0f;
        speed_mps = 0.0f;
      }
    }
  }
#else
  wheels.state = SENSOR_ERROR;
  s_dbg_valid = 0U;
  (void)now;
#endif

  s_dbg_wheel_rpm = wheel_rpm;
  s_dbg_speed_mps = speed_mps;
}

const wheel_sample_t *chassis_can_latest(void)
{
  return &wheels;
}

void chassis_can_inject_simulated(const wheel_sample_t *sample)
{
  if (sample != NULL) wheels = *sample;
}

int chassis_can_debug_line(uint32_t now_ms, char *buf, size_t buflen)
{
  int32_t motor_rpm = snapshot.motor_rpm;
  float speed_kmh = s_dbg_speed_mps * 3.6f;
  (void)now_ms;
  if ((buf == 0) || (buflen < 64U)) {
    return -1;
  }
  return snprintf(buf, buflen,
                  "CAN_RPM:\r\n%ld\r\nCAN_WHEEL_RPM:\r\n%.3f\r\nCAN_SPEED_MPS:\r\n%.3f\r\nCAN_SPEED_KMH:\r\n%.3f\r\nCAN_VALID:\r\n%u\r\nCAN_AGE_MS:\r\n%lu\r\n",
                  (long)motor_rpm,
                  (double)s_dbg_wheel_rpm,
                  (double)s_dbg_speed_mps,
                  (double)speed_kmh,
                  (unsigned)s_dbg_valid,
                  (unsigned long)s_dbg_age_ms);
}

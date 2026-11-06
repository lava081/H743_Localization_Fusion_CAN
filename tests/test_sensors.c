#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "yb_mra02.h"

static uint32_t test_tick;
uint32_t HAL_GetTick(void) { return test_tick; }

static void imu_frame(yb_mra02_context_t *c, uint8_t type, const void *payload, size_t payload_size, uint32_t now)
{
  uint8_t bytes[64] = {0x7EU, 0x23U, (uint8_t)(payload_size + 5U), type};
  assert(payload_size + 5U <= sizeof(bytes));
  if (payload_size != 0U) memcpy(bytes + 4, payload, payload_size);
  uint8_t sum = 0U;
  for (size_t i = 0U; i < payload_size + 4U; i++) sum = (uint8_t)(sum + bytes[i]);
  bytes[payload_size + 4U] = sum;
  for (size_t i = 0U; i < payload_size + 5U; i++) yb_mra02_parse_byte(c, bytes[i], now);
}

static void test_imu(void)
{
  yb_mra02_context_t c;
  const uint8_t raw[18] = {0};
  float quat[4] = {1.0F, 0.0F, 0.0F, 0.0F};
  float euler[3] = {0.1F, 0.2F, -0.3F};
  yb_mra02_context_init(&c);
  assert(c.sample.state == SENSOR_OFFLINE);
  imu_frame(&c, 0x04U, raw, sizeof(raw), 0U);
  imu_frame(&c, 0x16U, quat, sizeof(quat), 80U);
  imu_frame(&c, 0x26U, euler, sizeof(euler), 80U);
  assert(c.stats.valid_frame_count == 3U && c.stats.dropped_frame_estimate == 0U);
  yb_mra02_context_poll(&c, 101U);
  assert(!c.sample.raw_valid && c.sample.quaternion_valid && c.sample.euler_valid && c.sample.state == SENSOR_ONLINE);
  yb_mra02_context_poll(&c, 181U);
  assert(!c.sample.quaternion_valid && !c.sample.euler_valid && c.sample.state == SENSOR_TIMEOUT);
  yb_mra02_context_poll(&c, 182U);
  assert(c.stats.timeout_count == 1U);
  imu_frame(&c, 0x04U, raw, sizeof(raw), 183U);
  assert(c.sample.raw_valid && c.sample.state == SENSOR_ONLINE);
  quat[0] = NAN;
  imu_frame(&c, 0x16U, quat, sizeof(quat), 184U);
  assert(!c.sample.quaternion_valid && c.stats.value_error_count == 1U);
  memset(quat, 0, sizeof(quat));
  imu_frame(&c, 0x16U, quat, sizeof(quat), 185U);
  assert(!c.sample.quaternion_valid && c.stats.value_error_count == 2U);
  quat[0] = 1.1F;
  imu_frame(&c, 0x16U, quat, sizeof(quat), 186U);
  assert(c.sample.quaternion_valid && fabsf(c.sample.quaternion_wxyz[0] - 1.0F) < 1e-6F);
  euler[1] = INFINITY;
  imu_frame(&c, 0x26U, euler, sizeof(euler), 187U);
  assert(!c.sample.euler_valid && isfinite(c.sample.euler_rad[1]));
  euler[1] = FLT_MAX;
  imu_frame(&c, 0x26U, euler, sizeof(euler), 187U);
  assert(!c.sample.euler_valid && isfinite(c.sample.euler_rad[1]));
  uint32_t accepted = c.stats.valid_frame_count;
  imu_frame(&c, 0x04U, raw, 2U, 188U);
  imu_frame(&c, 0xFEU, raw, sizeof(raw), 189U);
  assert(c.stats.valid_frame_count == accepted && c.stats.length_error_count == 1U && c.stats.unsupported_frame_count == 1U);
  yb_mra02_context_init(&c);
  const uint8_t truncated[] = {0x7EU, 0x23U, 23U, 4U, 0U};
  for (size_t i = 0U; i < sizeof(truncated); i++) yb_mra02_parse_byte(&c, truncated[i], 10U);
  imu_frame(&c, 0x04U, raw, sizeof(raw), 111U);
  assert(c.stats.partial_timeout_count == 1U && c.sample.raw_valid);
  yb_mra02_context_init(&c);
  imu_frame(&c, 0x04U, raw, sizeof(raw), UINT32_MAX - 50U);
  yb_mra02_context_poll(&c, 25U);
  assert(c.sample.raw_valid);
  yb_mra02_context_poll(&c, 51U);
  assert(!c.sample.raw_valid && c.sample.state == SENSOR_TIMEOUT);
  yb_mra02_init();
  imu1_context.sample.raw_valid = true;
  imu1_context.stats.valid_frame_count = 22U;
  yb_mra02_init();
  assert(!imu1_context.sample.raw_valid && imu1_context.stats.valid_frame_count == 0U && imu1_state.state == SENSOR_OFFLINE);
  /* Fixed-size parser must tolerate arbitrary byte streams and oversized lengths. */
  uint32_t rng = 42U;
  for (uint32_t i = 0U; i < 20000U; i++) {
    rng = 1664525U * rng + 1013904223U;
    yb_mra02_parse_byte(&c, (uint8_t)(rng >> 24), i);
  }
  yb_mra02_context_poll(&c, 20101U);
  imu_frame(&c, 0x04U, raw, sizeof(raw), 20102U);
  assert(c.sample.raw_valid);
}


int main(void)
{
  test_imu();
  puts("raw IMU parser: validity, malformed input, expiry, wrap and recovery passed");
  return 0;
}

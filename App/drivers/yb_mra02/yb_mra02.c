#include "yb_mra02.h"
#include <math.h>
#include <string.h>

#define H1 0x7EU
#define H2 0x23U
#define RAW 0x04U
#define QUAT 0x16U
#define EULER 0x26U
#define LRAW 23U
#define LQUAT 21U
#define LEULER 17U
#define MAXL 64U
#define TIMEOUT 100U
#define G 9.80665F
#define PI 3.14159265358979323846F

yb_mra02_context_t imu1_context, imu2_context;
imu_state_t imu1_state, imu2_state;
static sensor_clock_fn_t event_clock;
static uint32_t source_epoch_generation;
void yb_mra02_set_clock(sensor_clock_fn_t clock){event_clock=clock;}

static int16_t r16(const uint8_t *p)
{
  return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static float rf(const uint8_t *p)
{
  uint32_t bits = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                  ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

static uint8_t next_type(uint8_t type)
{
  return type == RAW ? QUAT : type == QUAT ? EULER : RAW;
}

static void decode(yb_mra02_context_t *c, uint32_t now)
{
  uint8_t type = c->frame[3];
  const uint8_t *p = &c->frame[4];
  if (type == RAW && c->frame_length == LRAW) {
    for (uint8_t axis = 0U; axis < 3U; axis++) {
      c->sample.accel_mps2[axis] = (float)r16(p + 2U * axis) * (16.0F / 32767.0F) * G;
      c->sample.gyro_rps[axis] = (float)r16(p + 6U + 2U * axis) * (2000.0F / 32767.0F) * (PI / 180.0F);
      c->sample.mag_ut[axis] = (float)r16(p + 12U + 2U * axis) * (800.0F / 32767.0F);
    }
    c->sample.raw_valid = true;
    c->sample.raw_timestamp_ms = now;
    c->sample.raw_sequence++;
    c->sample.raw_receive_tick_us=event_clock?event_clock():0;
    c->sample.raw_receive_time_valid=event_clock!=0;
    c->stats.raw_frame_count++;
  } else if (type == QUAT && c->frame_length == LQUAT) {
    float quat[4], norm2 = 0.0F;
    for (uint8_t axis = 0U; axis < 4U; axis++) {
      quat[axis] = rf(p + 4U * axis);
      norm2 += quat[axis] * quat[axis];
    }
    /* The sensor supplies a unit quaternion. Reject corruption before publishing
       any component; normalize tolerable rounding/scaling error. */
    if (!isfinite(norm2) || norm2 < 0.25F || norm2 > 2.25F) {
      c->sample.quaternion_valid = false;
      c->stats.value_error_count++;
      return;
    }
    float scale = 1.0F / sqrtf(norm2);
    for (uint8_t axis = 0U; axis < 4U; axis++) c->sample.quaternion_wxyz[axis] = quat[axis] * scale;
    c->sample.quaternion_valid = true;
    c->sample.quaternion_timestamp_ms = now;
    c->stats.quaternion_frame_count++;
  } else if (type == EULER && c->frame_length == LEULER) {
    float euler[3];
    for (uint8_t axis = 0U; axis < 3U; axis++) {
      euler[axis] = rf(p + 4U * axis);
      if (!isfinite(euler[axis]) || fabsf(euler[axis]) > 4.0F * PI) {
        c->sample.euler_valid = false;
        c->stats.value_error_count++;
        return;
      }
    }
    memcpy(c->sample.euler_rad, euler, sizeof(euler));
    c->sample.euler_valid = true;
    c->sample.euler_timestamp_ms = now;
    c->sample.euler_sequence++;
    c->sample.euler_receive_tick_us=event_clock?event_clock():0;
    c->sample.euler_receive_time_valid=event_clock!=0;
    c->stats.euler_frame_count++;
  } else {
    if (type == RAW || type == QUAT || type == EULER) c->stats.length_error_count++;
    else c->stats.unsupported_frame_count++;
    return;
  }
  if (c->expected_type != 0U && type != c->expected_type) {
    uint8_t expected = c->expected_type;
    for (uint8_t missing = 1U; missing <= 2U; missing++) {
      expected = next_type(expected);
      if (expected == type) {
        c->stats.dropped_frame_estimate += missing;
        break;
      }
    }
  }
  c->expected_type = next_type(type);
  c->stats.valid_frame_count++;
  c->last_valid_ms = now;
  c->sample.timestamp_ms = now;
  c->sample.state = SENSOR_ONLINE;
}

void yb_mra02_context_init(yb_mra02_context_t *c)
{
  if (c == NULL) return;
  memset(c, 0, sizeof(*c));
  c->sample.state = SENSOR_OFFLINE;
  c->sample.source_epoch=++source_epoch_generation;
}

void yb_mra02_parse_byte(yb_mra02_context_t *c, uint8_t byte, uint32_t now)
{
  if (c == NULL) return;
  if (c->parser_state != 0U && (uint32_t)(now - c->last_byte_ms) > TIMEOUT) {
    c->parser_state = 0U;
    c->stats.partial_timeout_count++;
  }
  c->stats.rx_byte_count++;
  c->last_byte_ms = now;
  switch (c->parser_state) {
    case 0U:
      c->parser_state = byte == H1 ? 1U : 0U;
      if (c->parser_state == 1U) c->frame[0] = byte;
      break;
    case 1U:
      if (byte == H2) {
        c->frame[1] = byte;
        c->parser_state = 2U;
      } else {
        c->parser_state = byte == H1 ? 1U : 0U;
        if (c->parser_state == 1U) c->frame[0] = byte;
      }
      break;
    case 2U:
      c->frame_length = byte;
      c->frame[2] = byte;
      c->frame_index = 3U;
      c->checksum = (uint8_t)(c->frame[0] + c->frame[1] + byte);
      if (byte >= 5U && byte <= MAXL) c->parser_state = 3U;
      else {
        c->stats.length_error_count++;
        c->parser_state = byte == H1 ? 1U : 0U;
      }
      break;
    default:
      if (c->frame_index >= MAXL) {
        c->parser_state = 0U;
        break;
      }
      c->frame[c->frame_index++] = byte;
      if (c->frame_index < c->frame_length) c->checksum = (uint8_t)(c->checksum + byte);
      if (c->frame_index >= c->frame_length) {
        c->parser_state = 0U;
        if (c->checksum == c->frame[c->frame_length - 1U]) decode(c, now);
        else {
          c->stats.checksum_error_count++;
          /* A truncated frame may have consumed the next frame's first header. */
          if (byte == H1) c->parser_state = 1U;
        }
      }
      break;
  }
}

void yb_mra02_context_poll(yb_mra02_context_t *c, uint32_t now)
{
  if (c == NULL) return;
  if (c->sample.raw_valid && (uint32_t)(now - c->sample.raw_timestamp_ms) > TIMEOUT) c->sample.raw_valid = false;
  if (c->sample.quaternion_valid && (uint32_t)(now - c->sample.quaternion_timestamp_ms) > TIMEOUT) c->sample.quaternion_valid = false;
  if (c->sample.euler_valid && (uint32_t)(now - c->sample.euler_timestamp_ms) > TIMEOUT) c->sample.euler_valid = false;
  if (c->sample.state == SENSOR_ONLINE && (uint32_t)(now - c->last_valid_ms) > TIMEOUT) {
    c->sample.state = SENSOR_TIMEOUT;
    c->stats.timeout_count++;
  }
  if (c->parser_state != 0U && (uint32_t)(now - c->last_byte_ms) > TIMEOUT) {
    c->parser_state = 0U;
    c->stats.partial_timeout_count++;
  }
}

const imu_sample_t *yb_mra02_get_state(const yb_mra02_context_t *c) { return &c->sample; }
const yb_mra02_stats_t *yb_mra02_get_stats(const yb_mra02_context_t *c) { return &c->stats; }
void yb_mra02_init(void)
{
  yb_mra02_context_init(&imu1_context);
  yb_mra02_context_init(&imu2_context);
  imu1_state = (imu_state_t){ .sample = imu1_context.sample, .state = SENSOR_OFFLINE };
  imu2_state = (imu_state_t){ .sample = imu2_context.sample, .state = SENSOR_OFFLINE };
}
void yb_mra02_rx_byte(uint8_t byte, uint32_t now)
{
  yb_mra02_parse_byte(&imu1_context, byte, now);
  imu1_state.sample = imu1_context.sample;
  imu1_state.state = imu1_context.sample.state;
}
void yb_mra02_poll(uint32_t now)
{
  yb_mra02_context_poll(&imu1_context, now);
  imu1_state.sample = imu1_context.sample;
  imu1_state.state = imu1_context.sample.state;
}
const imu_sample_t *yb_mra02_latest(void) { return yb_mra02_get_state(&imu1_context); }
const yb_mra02_stats_t *yb_mra02_stats(void) { return yb_mra02_get_stats(&imu1_context); }

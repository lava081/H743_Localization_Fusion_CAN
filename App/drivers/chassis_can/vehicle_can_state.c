#include "vehicle_can_state.h"
#include "stm32h7xx_hal.h"
#include <math.h>
#include <string.h>

#define HEPU_CAN_ID_STATUS  0x150U
#define HEPU_CAN_ID_SPEED   0x151U
#define HEPU_CAN_ID_TORQUE  0x152U

#define HEPU_SPD_OFFSET_RPM     15000
#define HEPU_TQ_OFFSET_NM       500.0f
#define HEPU_TQ_SCALE_NM        0.1f
#define HEPU_TEMP_OFFSET_DEGC   40
#define HEPU_PWR_SCALE_KW       0.01f

volatile Vehicle_CAN_State g_vehicle_can_state;

static uint16_t read_u16_le(const uint8_t *data)
{
  return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint8_t hepu_checksum_ok(const uint8_t data[8])
{
  uint8_t sum = (uint8_t)(data[0] + data[1] + data[2] + data[3] +
                          data[4] + data[5] + data[6]);
  uint8_t expect = (uint8_t)(sum ^ 0xFFU);
  return (expect == data[7]) ? 1U : 0U;
}

static uint8_t float_near(float a, float b, float eps)
{
  return (fabsf(a - b) <= eps) ? 1U : 0U;
}

static sensor_clock_fn_t event_clock;
static uint32_t input_epoch;
void Vehicle_CAN_State_SetClock(sensor_clock_fn_t clock){event_clock=clock;}
void Vehicle_CAN_State_Init(void)
{
  input_epoch++;
  memset((void *)&g_vehicle_can_state, 0, sizeof(g_vehicle_can_state));
}

void Vehicle_CAN_State_InvalidateSpeed(void)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  g_vehicle_can_state.speed_valid = 0U;
  if (key == 0U) __enable_irq();
}
void Vehicle_CAN_State_InvalidateTime(void)
{
  uint32_t key=__get_PRIMASK();__disable_irq();
  input_epoch++;g_vehicle_can_state.speed_valid=0;
  g_vehicle_can_state.timing=(fusion_input_time_t){0};
  if(!key)__enable_irq();
}

void Vehicle_CAN_State_ProcessFrame(uint32_t can_id, const uint8_t data[8], uint32_t now_ms)
{
  if (data == NULL || (can_id != HEPU_CAN_ID_STATUS && can_id != HEPU_CAN_ID_SPEED && can_id != HEPU_CAN_ID_TORQUE)) return;
  g_vehicle_can_state.last_can_id = can_id;
  memcpy((void *)g_vehicle_can_state.last_can_data, data, 8U);

  switch (can_id) {
    case HEPU_CAN_ID_STATUS:
      g_vehicle_can_state.motor_status = data[0];
      g_vehicle_can_state.motor_fault = data[1];
      break;

    case HEPU_CAN_ID_SPEED: {
      /* 0x151 MCU_Sts2: MotActSpd @ B1-2 u16 LE, factor=1, offset=-15000 */
      if (hepu_checksum_ok(data) == 0U) {
        g_vehicle_can_state.sts2_checksum_ok = 0U;
        g_vehicle_can_state.speed_valid = 0U;
        break;
      }

      {
        uint16_t raw_speed = read_u16_le(&data[1]);
        uint16_t raw_torque = read_u16_le(&data[4]);

        g_vehicle_can_state.motor_mode = (uint8_t)(data[0] & 0x0FU);
        g_vehicle_can_state.hv_ready = (uint8_t)((data[0] >> 4) & 0x01U);
        g_vehicle_can_state.torque_valid = (uint8_t)((data[0] >> 5) & 0x01U);
        g_vehicle_can_state.speed_valid = (uint8_t)((data[0] >> 6) & 0x01U);
        g_vehicle_can_state.motor_rpm = (int32_t)raw_speed - HEPU_SPD_OFFSET_RPM;
        g_vehicle_can_state.motor_temp_degC = (int32_t)data[3] - HEPU_TEMP_OFFSET_DEGC;
        g_vehicle_can_state.motor_torque_nm =
            ((float)raw_torque * HEPU_TQ_SCALE_NM) - HEPU_TQ_OFFSET_NM;
        g_vehicle_can_state.fault_level = (uint8_t)(data[6] & 0x07U);
        g_vehicle_can_state.sts2_counter = (uint8_t)((data[6] >> 4) & 0x0FU);
        g_vehicle_can_state.sts2_checksum_ok = 1U;
        g_vehicle_can_state.last_speed_ms = now_ms;
        uint64_t sequence=g_vehicle_can_state.timing.source_sequence+1U;
        uint64_t event_us=event_clock?event_clock():0;
        g_vehicle_can_state.timing=(fusion_input_time_t){.source_id=31,.source_epoch=input_epoch,
          .source_sequence=sequence,.event=10,.event_tick_us=event_us,.receive_tick_us=event_us,.event_time_valid=event_clock!=0};
        g_vehicle_can_state.speed_frame_seen = 1U;
      }
      break;
    }

    case HEPU_CAN_ID_TORQUE: {
      /* 0x152 MCU_Sts3: torque limits / power, same checksum rule */
      if (hepu_checksum_ok(data) == 0U) {
        g_vehicle_can_state.lim_checksum_ok = 0U;
        break;
      }

      {
        uint16_t raw_drive = read_u16_le(&data[0]);
        uint16_t raw_regen = read_u16_le(&data[2]);
        uint16_t raw_pwr = read_u16_le(&data[4]);

        g_vehicle_can_state.drive_tq_lim_nm =
            ((float)raw_drive * HEPU_TQ_SCALE_NM) - HEPU_TQ_OFFSET_NM;
        g_vehicle_can_state.regen_tq_lim_nm =
            ((float)raw_regen * HEPU_TQ_SCALE_NM) - HEPU_TQ_OFFSET_NM;
        g_vehicle_can_state.motor_pwr_kw = (float)raw_pwr * HEPU_PWR_SCALE_KW;
        g_vehicle_can_state.drive_tq_lim_vld = (uint8_t)(data[6] & 0x01U);
        g_vehicle_can_state.regen_tq_lim_vld = (uint8_t)((data[6] >> 1) & 0x01U);
        g_vehicle_can_state.lim_counter = (uint8_t)((data[6] >> 4) & 0x0FU);
        g_vehicle_can_state.lim_checksum_ok = 1U;
      }
      break;
    }

    default:
      return;
  }

  g_vehicle_can_state.can_rx_count++;
  g_vehicle_can_state.last_update_ms = now_ms;
}

void Vehicle_CAN_State_GetSnapshot(Vehicle_CAN_State *snapshot)
{
  if (snapshot == 0) {
    return;
  }

  uint32_t key = __get_PRIMASK();
  __disable_irq();
  *snapshot = g_vehicle_can_state;
  if (key == 0U) __enable_irq();
}

uint8_t Vehicle_CAN_State_ProtocolSelfCheck(void)
{
  /* Stationary capture 0x151: 56 98 3A 45 88 13 F3 04 */
  static const uint8_t f151[8] = {
      0x56U, 0x98U, 0x3AU, 0x45U, 0x88U, 0x13U, 0xF3U, 0x04U
  };
  /* Capture 0x152: 88 13 88 13 00 00 A0 29 */
  static const uint8_t f152[8] = {
      0x88U, 0x13U, 0x88U, 0x13U, 0x00U, 0x00U, 0xA0U, 0x29U
  };
  uint16_t raw_speed;
  uint16_t raw_torque;
  int32_t motor_rpm;
  float motor_torque;
  int32_t motor_temp;
  uint8_t speed_valid;
  uint8_t fault_level;
  uint8_t counter;
  float drive_lim;
  float regen_lim;
  float pwr;

  if (hepu_checksum_ok(f151) == 0U) {
    return 0U;
  }

  raw_speed = read_u16_le(&f151[1]);
  motor_rpm = (int32_t)raw_speed - HEPU_SPD_OFFSET_RPM;
  raw_torque = read_u16_le(&f151[4]);
  motor_torque = ((float)raw_torque * HEPU_TQ_SCALE_NM) - HEPU_TQ_OFFSET_NM;
  motor_temp = (int32_t)f151[3] - HEPU_TEMP_OFFSET_DEGC;
  speed_valid = (uint8_t)((f151[0] >> 6) & 0x01U);
  fault_level = (uint8_t)(f151[6] & 0x07U);
  counter = (uint8_t)((f151[6] >> 4) & 0x0FU);

  if (raw_speed != 15000U) {
    return 0U;
  }
  if (motor_rpm != 0) {
    return 0U;
  }
  if (raw_torque != 5000U) {
    return 0U;
  }
  if (float_near(motor_torque, 0.0f, 0.001f) == 0U) {
    return 0U;
  }
  if (motor_temp != 29) {
    return 0U;
  }
  if (speed_valid != 1U) {
    return 0U;
  }
  if (fault_level != 3U) {
    return 0U;
  }
  if (counter != 15U) {
    return 0U;
  }

  if (hepu_checksum_ok(f152) == 0U) {
    return 0U;
  }

  drive_lim = ((float)read_u16_le(&f152[0]) * HEPU_TQ_SCALE_NM) - HEPU_TQ_OFFSET_NM;
  regen_lim = ((float)read_u16_le(&f152[2]) * HEPU_TQ_SCALE_NM) - HEPU_TQ_OFFSET_NM;
  pwr = (float)read_u16_le(&f152[4]) * HEPU_PWR_SCALE_KW;

  if (float_near(drive_lim, 0.0f, 0.001f) == 0U) {
    return 0U;
  }
  if (float_near(regen_lim, 0.0f, 0.001f) == 0U) {
    return 0U;
  }
  if (float_near(pwr, 0.0f, 0.001f) == 0U) {
    return 0U;
  }

  return 1U;
}

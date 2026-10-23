#ifndef VEHICLE_CAN_STATE_H
#define VEHICLE_CAN_STATE_H

#include <stdint.h>
#include "fusion_types.h"

typedef struct
{
  uint32_t can_rx_count;
  uint32_t last_update_ms;
  uint32_t last_speed_ms;
  fusion_input_time_t timing;
  uint32_t last_can_id;
  uint8_t last_can_data[8];
  uint8_t motor_status;
  uint8_t motor_fault;
  uint8_t speed_frame_seen;
  uint8_t motor_mode;
  uint8_t hv_ready;
  uint8_t torque_valid;
  uint8_t speed_valid;
  uint8_t fault_level;
  uint8_t sts2_counter;
  uint8_t sts2_checksum_ok;
  int32_t motor_rpm;
  int32_t motor_temp_degC;
  float motor_torque_nm;
  float drive_tq_lim_nm;
  float regen_tq_lim_nm;
  float motor_pwr_kw;
  uint8_t drive_tq_lim_vld;
  uint8_t regen_tq_lim_vld;
  uint8_t lim_counter;
  uint8_t lim_checksum_ok;
} Vehicle_CAN_State;

extern volatile Vehicle_CAN_State g_vehicle_can_state;

void Vehicle_CAN_State_Init(void);
void Vehicle_CAN_State_SetClock(sensor_clock_fn_t);
void Vehicle_CAN_State_InvalidateSpeed(void);
void Vehicle_CAN_State_InvalidateTime(void);
void Vehicle_CAN_State_ProcessFrame(uint32_t can_id, const uint8_t data[8], uint32_t now_ms);
void Vehicle_CAN_State_GetSnapshot(Vehicle_CAN_State *snapshot);
uint8_t Vehicle_CAN_State_ProtocolSelfCheck(void);

#endif

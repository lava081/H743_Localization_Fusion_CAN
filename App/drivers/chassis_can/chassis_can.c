#include "chassis_can.h"
extern volatile uint32_t g_boot_fault_code,g_boot_hal_status,g_boot_dma_error;
#include "vehicle_can_config.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static wheel_sample_t wheels;
static FDCAN_HandleTypeDef *s_fdcan;
static float s_dbg_wheel_rpm;
static float s_dbg_speed_mps;
static uint8_t s_dbg_valid;
static uint32_t s_dbg_age_ms;
static uint8_t s_fdcan_msp_fail;
static uint8_t s_can_hw_ok;
static uint8_t s_protocol_ok;
static Vehicle_CAN_State snapshot;
#define CAN_RX_CALLBACK_BUDGET 16U

static void chassis_can_force_offline(void)
{
  s_fdcan = 0;
  s_can_hw_ok = 0U;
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

static uint8_t chassis_fdcan_hw_init(FDCAN_HandleTypeDef *hfdcan)
{
  hfdcan->Instance = FDCAN1;
  hfdcan->Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan->Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan->Init.AutoRetransmission = DISABLE;
  hfdcan->Init.TransmitPause = DISABLE;
  hfdcan->Init.ProtocolException = DISABLE;
  hfdcan->Init.NominalPrescaler = 4;
  hfdcan->Init.NominalSyncJumpWidth = 8;
  hfdcan->Init.NominalTimeSeg1 = 31;
  hfdcan->Init.NominalTimeSeg2 = 8;
  hfdcan->Init.DataPrescaler = 4;
  hfdcan->Init.DataSyncJumpWidth = 8;
  hfdcan->Init.DataTimeSeg1 = 31;
  hfdcan->Init.DataTimeSeg2 = 8;
  hfdcan->Init.MessageRAMOffset = 0;
  hfdcan->Init.StdFiltersNbr = 1;
  hfdcan->Init.ExtFiltersNbr = 0;
  hfdcan->Init.RxFifo0ElmtsNbr = 16;
  hfdcan->Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
  hfdcan->Init.RxFifo1ElmtsNbr = 0;
  hfdcan->Init.RxBuffersNbr = 0;
  hfdcan->Init.TxEventsNbr = 0;
  hfdcan->Init.TxBuffersNbr = 0;
  hfdcan->Init.TxFifoQueueElmtsNbr = 0;
  hfdcan->Init.TxElmtSize = FDCAN_DATA_BYTES_8;
  s_fdcan_msp_fail = 0U;
  if (HAL_FDCAN_Init(hfdcan) != HAL_OK) { g_boot_fault_code=0xFC01U; g_boot_hal_status=HAL_ERROR;
    return 1U;
  }
  if (s_fdcan_msp_fail != 0U) {
    return 2U;
  }
  return 0U;
}

void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef *hfdcan)
{
  GPIO_InitTypeDef gpio = {0};
  if (hfdcan->Instance != FDCAN1) return;
  /* PLL2 is configured once by SystemClock_Config and is shared with ADC.
     Reprogramming it here changes the live wheel ADC clock. */
  __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_PLL2);
  if (HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN) != 80000000U) {
    s_fdcan_msp_fail = 1U;
    return;
  }

  __HAL_RCC_FDCAN_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF9_FDCAN1;
  HAL_GPIO_Init(GPIOB, &gpio);
  HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t interrupts)
{
  FDCAN_RxHeaderTypeDef header;
  /* HAL copies the DLC payload before the classic-frame length gate. */
  uint8_t data[64] = {0};
  if ((hfdcan->Instance != FDCAN1) || ((interrupts & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)) {
    return;
  }

  /* Never drain indefinitely when another node saturates the bus. */
  for (uint32_t processed = 0U; processed < CAN_RX_CALLBACK_BUDGET &&
       HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) != 0U; processed++) {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
      break;
    }
    if ((header.IdType == FDCAN_STANDARD_ID) &&
        (header.RxFrameType == FDCAN_DATA_FRAME) &&
        (header.DataLength == FDCAN_DLC_BYTES_8)) {
      Vehicle_CAN_State_ProcessFrame(header.Identifier, data, HAL_GetTick());
    }
  }
}

uint8_t chassis_can_init(FDCAN_HandleTypeDef *a, FDCAN_HandleTypeDef *r)
{
  FDCAN_FilterTypeDef filter = {0};
  (void)r;
  chassis_can_force_offline();
  Vehicle_CAN_State_Init();
  s_protocol_ok = Vehicle_CAN_State_ProtocolSelfCheck();
  if (s_protocol_ok == 0U) {
    return 1U;
  }
  if (chassis_can_speed_self_check() == 0U) {
    s_protocol_ok = 0U;
    return 1U;
  }
  if (a == 0) {
    return 2U;
  }

  if (chassis_fdcan_hw_init(a) != 0U) {
    chassis_can_force_offline();
    return 3U;
  }

  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0;
  filter.FilterType = FDCAN_FILTER_RANGE;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = 0x150U;
  filter.FilterID2 = 0x152U;

  if ((HAL_FDCAN_ConfigFilter(a, &filter) != HAL_OK) ||
      (HAL_FDCAN_ConfigRxFifoOverwrite(a, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_OVERWRITE) != HAL_OK) ||
      (HAL_FDCAN_ConfigGlobalFilter(a, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) ||
      (HAL_FDCAN_ActivateNotification(a, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) ||
      (HAL_FDCAN_Start(a) != HAL_OK)) {
    (void)HAL_FDCAN_DeactivateNotification(a, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    (void)HAL_FDCAN_Stop(a);
    chassis_can_force_offline();
    return 4U;
  }

  s_fdcan = a;
  s_can_hw_ok = 1U;
  wheels.state = SENSOR_ERROR;
  return 0U;
}

void chassis_can_poll(uint32_t now)
{
  uint32_t last_speed_ms;
  uint8_t speed_seen;
  float wheel_rpm = 0.0f;
  float speed_mps = 0.0f;

  if (s_can_hw_ok == 0U) {
    chassis_can_force_offline();
    return;
  }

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
    FDCAN_ProtocolStatusTypeDef protocol = {0};
    uint8_t fdcan_ok = (s_fdcan != 0) && (HAL_FDCAN_GetState(s_fdcan) == HAL_FDCAN_STATE_BUSY) &&
        (HAL_FDCAN_GetProtocolStatus(s_fdcan, &protocol) == HAL_OK) && !protocol.BusOff;
    uint8_t gate_ok = chassis_can_wheel_gate_ok(now, last_speed_ms, speed_seen);
    if (!fdcan_ok) Vehicle_CAN_State_InvalidateSpeed();

    if ((fdcan_ok != 0U) && (gate_ok != 0U)) {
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
      wheels.state = fdcan_ok && speed_seen && (uint32_t)(now - last_speed_ms) > CHASSIS_CAN_TIMEOUT_MS ? SENSOR_TIMEOUT : SENSOR_ERROR;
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

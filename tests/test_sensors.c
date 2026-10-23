#include <assert.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "yb_mra02.h"
#include "wheel_speed_manager.h"
#include "chassis_can.h"

uint32_t host_irq_mask;
volatile uint32_t g_boot_fault_code, g_boot_hal_status, g_boot_dma_error;
static uint32_t test_tick, can_clock = 80000000U, fifo_pending, fifo_reads, fifo_continuous;
static uint8_t can_bus_off, can_started, can_start_fail;
static uint32_t rx_id_type, rx_frame_type, rx_length = FDCAN_DLC_BYTES_8;
static uint8_t rx_payload[8];
static uint64_t sensor_event_us;
static uint64_t sensor_clock(void){return sensor_event_us;}
static FDCAN_FilterTypeDef configured_filter;
uint32_t HAL_GetTick(void) { return test_tick; }
uint32_t HAL_RCCEx_GetPeriphCLKFreq(uint32_t p) { (void)p; return can_clock; }
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *h) { HAL_FDCAN_MspInit(h); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, const FDCAN_FilterTypeDef *f) { (void)h; configured_filter = *f; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *h, uint32_t f, uint32_t m) { (void)h; assert(f == FDCAN_RX_FIFO0 && m == FDCAN_RX_FIFO_OVERWRITE); return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d) { (void)h; (void)a; (void)b; (void)c; (void)d; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t m, uint32_t b) { (void)h; (void)m; (void)b; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_DeactivateNotification(FDCAN_HandleTypeDef *h, uint32_t m) { (void)h; (void)m; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { (void)h; can_started = !can_start_fail; return can_start_fail ? HAL_ERROR : HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h) { (void)h; can_started = 0U; return HAL_OK; }
HAL_FDCAN_StateTypeDef HAL_FDCAN_GetState(const FDCAN_HandleTypeDef *h) { (void)h; return can_started ? HAL_FDCAN_STATE_BUSY : 0U; }
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *s) { (void)h; s->BusOff = can_bus_off; return HAL_OK; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *h, uint32_t fifo) { (void)h; (void)fifo; return fifo_continuous ? 1U : fifo_pending; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo, FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
  (void)h; (void)fifo;
  *header = (FDCAN_RxHeaderTypeDef){ .Identifier = 0x151U, .IdType = rx_id_type, .RxFrameType = rx_frame_type, .DataLength = rx_length };
  memcpy(data, rx_payload, sizeof(rx_payload));
  if (rx_length == FDCAN_DLC_BYTES_64) memset(data + 8, 0, 56U);
  if (fifo_pending) fifo_pending--;
  fifo_reads++;
  return HAL_OK;
}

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
  imu2_context.sample.raw_valid = true;
  imu2_context.stats.valid_frame_count = 22U;
  yb_mra02_init();
  assert(!imu2_context.sample.raw_valid && imu2_context.stats.valid_frame_count == 0U && imu2_state.state == SENSOR_OFFLINE);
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

static PhysicalWheelSpeed physical(float speed, uint32_t timestamp)
{
  return (PhysicalWheelSpeed){ .timestamp_ms = timestamp, .wheel_fl_mps = speed, .wheel_fr_mps = speed,
      .wheel_valid_fl = 1U, .wheel_valid_fr = 1U, .physical_vehicle_speed_mps = speed, .physical_valid = 1U };
}

static void test_wheel_manager(void)
{
  WheelSpeedData out;
  PhysicalWheelSpeed p = physical(10.0F, 100U);
  wheel_sample_t c = { .timestamp_ms = 100U, .linear_mps = 10.0F, .state = SENSOR_ONLINE };
  p.timing=(fusion_input_time_t){.source_id=30,.source_epoch=9,.source_sequence=UINT64_C(0x100000007),
    .event=7,.event_tick_us=88000,.receive_tick_us=99000,.interval_start_tick_us=77000,.interval_end_tick_us=88000,.event_time_valid=1};
  c.timing=(fusion_input_time_t){.source_id=31,.source_epoch=4,.source_sequence=28,
    .event=10,.event_tick_us=98000,.receive_tick_us=98000,.event_time_valid=1};
  WheelSpeedManager_Init();
  WheelSpeedManager_SetSlipContext(10.0F, 1U, 0.0F, 1U);
  for (unsigned i = 0; i < 20; i++) WheelSpeedManager_Update(100U, &p, &c);
  WheelSpeedManager_GetLatest(&out);
  assert(out.valid && out.source == WHEEL_SOURCE_PHYSICAL && !out.slip_suspected && out.slip_reason == 0U);
  assert(!memcmp(&out.timing,&p.timing,sizeof(p.timing)));
  WheelSpeedManager_Update(100U,NULL,&c);WheelSpeedManager_GetLatest(&out);
  assert(out.valid && out.source==WHEEL_SOURCE_CAN && !memcmp(&out.timing,&c.timing,sizeof(c.timing)));
  p = physical(-10.0F, 100U); c.linear_mps = -10.0F;
  for (unsigned i = 0; i < 20; i++) WheelSpeedManager_Update(100U, &p, &c);
  WheelSpeedManager_GetLatest(&out);
  assert(out.vehicle_speed_mps == -10.0F && !out.slip_suspected);
  WheelSpeedManager_SetSlipContext(1.0F, 1U, 0.0F, 1U);
  for (unsigned i = 0; i < WHEEL_SLIP_CONFIRM_COUNT; i++) WheelSpeedManager_Update(100U, &p, &c);
  WheelSpeedManager_GetLatest(&out);
  assert(out.slip_suspected && (out.slip_reason & WHEEL_SLIP_REASON_PHYSICAL_GNSS));
  WheelSpeedManager_SetSlipContext(NAN, 1U, NAN, 1U);
  for (unsigned i = 0; i < 20; i++) WheelSpeedManager_Update(100U, &p, &c);
  WheelSpeedManager_GetLatest(&out);
  assert(out.slip_suspected && (out.slip_reason & WHEEL_SLIP_REASON_SENSOR_INSUFFICIENT));
  WheelSpeedManager_SetSlipContext(10.0F, 1U, 0.0F, 1U);
  for (unsigned i = 0; i < WHEEL_SLIP_CLEAR_COUNT; i++) WheelSpeedManager_Update(100U, &p, &c);
  WheelSpeedManager_GetLatest(&out); assert(!out.slip_suspected);

  WheelSpeedManager_Init();
  c.timestamp_ms = 0U;
  WheelSpeedManager_Update(0U, NULL, &c);
  WheelSpeedManager_Update(0U, NULL, &c);
  WheelSpeedManager_Init();
  WheelSpeedManager_Update(0U, NULL, &c);
  assert(WheelSpeedManager_State() == WHEEL_STATE_PHYSICAL_ACTIVE);
  WheelSpeedManager_Update(0U, NULL, &c);
  WheelSpeedManager_Update(0U, NULL, &c);
  WheelSpeedManager_GetLatest(&out);
  assert(out.valid && out.can_valid && out.source == WHEEL_SOURCE_CAN && out.timestamp_ms == 0U);
  WheelSpeedManager_Update(500U, NULL, &c);
  WheelSpeedManager_GetLatest(&out); assert(out.valid && out.timestamp_ms == 0U);
  WheelSpeedManager_Update(501U, NULL, &c);
  WheelSpeedManager_GetLatest(&out); assert(!out.valid && out.can_age_ms == 501U);
  c.timestamp_ms = 502U;
  WheelSpeedManager_Update(502U, NULL, &c);
  WheelSpeedManager_GetLatest(&out); assert(out.valid && out.source == WHEEL_SOURCE_CAN);
  p = physical(2.0F, 502U);
  for (unsigned i = 0; i < PHYSICAL_RECOVERY_CONFIRM_COUNT; i++) WheelSpeedManager_Update(502U, &p, &c);
  WheelSpeedManager_GetLatest(&out); assert(out.valid && out.source == WHEEL_SOURCE_PHYSICAL);
  p.wheel_fr_mps = -2.0F;
  WheelSpeedManager_Update(502U, &p, &c);
  WheelSpeedManager_GetLatest(&out); assert(!out.physical_valid && out.direction_mismatch);
  p = physical(NAN, 502U);
  WheelSpeedManager_Update(502U, &p, &c);
  WheelSpeedManager_GetLatest(&out); assert(!out.physical_valid && isfinite(out.vehicle_speed_mps));
  WheelSpeedManager_Init();
  p = physical(2.0F, UINT32_MAX - 5U);
  WheelSpeedManager_Update(10U, &p, NULL);
  WheelSpeedManager_GetLatest(&out); assert(out.valid && out.physical_age_ms == 16U);
  WheelSpeedManager_Update(16U, &p, NULL);
  WheelSpeedManager_GetLatest(&out); assert(!out.physical_valid);
}

static void test_slip_is_scoped_to_selected_wheel(void)
{
  WheelSpeedData out;
  PhysicalWheelSpeed p=physical(10.0F,100U);
  wheel_sample_t c={.timestamp_ms=100U,.linear_mps=1.0F,.state=SENSOR_ONLINE};
  WheelSpeedManager_Init();WheelSpeedManager_SetSlipContext(1,1,0,1);
  for(unsigned k=0;k<WHEEL_SLIP_CONFIRM_COUNT;++k)WheelSpeedManager_Update(100,&p,&c);
  WheelSpeedManager_GetLatest(&out);assert(out.slip_suspected);
  WheelSpeedManager_Update(100,NULL,&c);
  WheelSpeedManager_GetLatest(&out);
  assert(out.valid && out.source==WHEEL_SOURCE_CAN);
  for(unsigned k=0;k<10;++k)WheelSpeedManager_Update(100,NULL,&c);
  WheelSpeedManager_GetLatest(&out);
  assert(out.source==WHEEL_SOURCE_CAN && !out.slip_suspected);
  /* CAN itself can slip. It must be checked even without physical sensors. */
  c.linear_mps=10;
  for(unsigned k=0;k<WHEEL_SLIP_CONFIRM_COUNT;++k)WheelSpeedManager_Update(100,NULL,&c);
  WheelSpeedManager_GetLatest(&out);assert(out.slip_suspected);
  WheelSpeedManager_SetSlipContext(10,1,0,1);
  for(unsigned k=0;k<WHEEL_SLIP_CLEAR_COUNT;++k)WheelSpeedManager_Update(100,NULL,&c);
  WheelSpeedManager_GetLatest(&out);assert(!out.slip_suspected);
}

static void test_bad_doppler_does_not_poison_wheel(void)
{
  WheelSpeedData out;
  wheel_sample_t c={.timestamp_ms=2000U,.linear_mps=2.0F,.state=SENSOR_ONLINE};
  gnss_sample_t a={.state=SENSOR_ONLINE,.timestamp_ms=0U,.ground_speed_valid=1U,
      .ground_speed_mps=20.0F,.velocity_accuracy_mps=0.1F,.rtk_status=1U};
  gnss_sample_t b=a;b.timestamp_ms=2000U;b.velocity_accuracy_mps=10.0F;
  WheelSpeedManager_Init();
  WheelSpeedManager_SetNavigationContext(2000U,&a,&b,NULL);
  for(unsigned k=0;k<20;++k)WheelSpeedManager_Update(2000U,NULL,&c);
  WheelSpeedManager_GetLatest(&out);assert(out.valid && !out.slip_suspected);
  b.velocity_accuracy_mps=0.1F;
  WheelSpeedManager_SetNavigationContext(2000U,&a,&b,NULL);
  for(unsigned k=0;k<20;++k)WheelSpeedManager_Update(2000U,NULL,&c);
  WheelSpeedManager_GetLatest(&out);assert(out.slip_suspected);
}

static void speed_frame(int32_t rpm, uint8_t valid)
{
  memset(rx_payload, 0, sizeof(rx_payload));
  rx_payload[0] = valid ? 0x40U : 0U;
  uint16_t raw = (uint16_t)(rpm + 15000);
  rx_payload[1] = (uint8_t)raw; rx_payload[2] = (uint8_t)(raw >> 8);
  uint8_t checksum = 0U;
  for (unsigned i = 0; i < 7U; i++) checksum = (uint8_t)(checksum + rx_payload[i]);
  rx_payload[7] = (uint8_t)(checksum ^ 0xFFU);
}

static void test_can(void)
{
  FDCAN_HandleTypeDef handle = {0};
  Vehicle_CAN_State copy;
  assert(Vehicle_CAN_State_ProtocolSelfCheck() && chassis_can_speed_self_check());
  assert(chassis_can_init(&handle, NULL) == 0U);
  Vehicle_CAN_State_SetClock(sensor_clock);sensor_event_us=UINT64_C(0x100000009);
  assert(configured_filter.FilterType == FDCAN_FILTER_RANGE && configured_filter.FilterID1 == 0x150U && configured_filter.FilterID2 == 0x152U);
  speed_frame(-5000, 1U);
  test_tick = 0U; fifo_pending = 1U;
  HAL_FDCAN_RxFifo0Callback(&handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  chassis_can_poll(0U);
  assert(chassis_can_latest()->state == SENSOR_ONLINE && fabsf(chassis_can_latest()->linear_mps + 11.5761634F) < 0.0001F);
  host_irq_mask = 1U; Vehicle_CAN_State_GetSnapshot(&copy); assert(host_irq_mask == 1U);
  host_irq_mask = 0U; Vehicle_CAN_State_GetSnapshot(&copy); assert(host_irq_mask == 0U);
  assert(copy.motor_rpm == -5000 && copy.last_speed_ms == 0U);
  assert(copy.timing.source_id==31 && copy.timing.source_sequence==1 &&
    copy.timing.event_tick_us==sensor_event_us && copy.timing.event_time_valid &&
    !copy.timing.physical_event_verified && !copy.timing.uncertainty_known);
  assert(!memcmp(&chassis_can_latest()->timing,&copy.timing,sizeof(copy.timing)));
  Vehicle_CAN_State_ProcessFrame(0x777U, rx_payload, 10U);
  Vehicle_CAN_State_GetSnapshot(&copy); assert(copy.last_can_id == 0x151U && copy.can_rx_count == 1U);
  chassis_can_poll(500U); assert(chassis_can_latest()->state == SENSOR_ONLINE);
  chassis_can_poll(501U); assert(chassis_can_latest()->state == SENSOR_TIMEOUT && chassis_can_latest()->linear_mps == 0.0F);
  rx_payload[7] ^= 1U;
  Vehicle_CAN_State_ProcessFrame(0x151U, rx_payload, 502U);
  chassis_can_poll(502U); assert(chassis_can_latest()->state != SENSOR_ONLINE);
  speed_frame(1000, 1U);
  Vehicle_CAN_State_ProcessFrame(0x151U, rx_payload, 503U);
  chassis_can_poll(503U); assert(chassis_can_latest()->state == SENSOR_ONLINE);
  can_bus_off = 1U; chassis_can_poll(503U); assert(chassis_can_latest()->state == SENSOR_ERROR);
  can_bus_off = 0U;
  chassis_can_poll(503U); assert(chassis_can_latest()->state != SENSOR_ONLINE);
  speed_frame(1000, 0U);
  Vehicle_CAN_State_ProcessFrame(0x151U, rx_payload, 504U);
  chassis_can_poll(504U); assert(chassis_can_latest()->state == SENSOR_ERROR);
  speed_frame(1000, 1U);
  fifo_continuous = 1U; fifo_reads = 0U; test_tick = 505U;
  HAL_FDCAN_RxFifo0Callback(&handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  assert(fifo_reads == 16U); fifo_continuous = 0U;
  uint32_t valid_time = g_vehicle_can_state.last_speed_ms;
  rx_id_type = FDCAN_EXTENDED_ID; fifo_pending = 1U; test_tick = 506U;
  HAL_FDCAN_RxFifo0Callback(&handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  assert(g_vehicle_can_state.last_speed_ms == valid_time);
  rx_id_type = FDCAN_STANDARD_ID; rx_frame_type = FDCAN_REMOTE_FRAME; fifo_pending = 1U;
  HAL_FDCAN_RxFifo0Callback(&handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  assert(g_vehicle_can_state.last_speed_ms == valid_time);
  rx_frame_type = FDCAN_DATA_FRAME; rx_length = FDCAN_DLC_BYTES_64; fifo_pending = 1U;
  HAL_FDCAN_RxFifo0Callback(&handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  assert(g_vehicle_can_state.last_speed_ms == valid_time);
  rx_length = FDCAN_DLC_BYTES_8;
  uint32_t old_epoch=g_vehicle_can_state.timing.source_epoch;
  Vehicle_CAN_State_InvalidateTime();assert(!g_vehicle_can_state.speed_valid && !g_vehicle_can_state.timing.event_time_valid);
  Vehicle_CAN_State_ProcessFrame(0x151,rx_payload,507);
  assert(g_vehicle_can_state.timing.source_epoch!=old_epoch);
  can_clock = 50000000U; assert(chassis_can_init(&handle, NULL) != 0U); chassis_can_poll(507U); assert(chassis_can_latest()->state == SENSOR_ERROR);
  can_clock = 80000000U; can_start_fail = 1U; assert(chassis_can_init(&handle, NULL) != 0U && !can_started);
  can_start_fail = 0U; assert(chassis_can_init(&handle, NULL) == 0U);
  chassis_can_poll(507U); assert(chassis_can_latest()->state != SENSOR_ONLINE);
}

static int diagnostic_fixtures;
static void test_wheel_diagnostic(void)
{
  char line[512],tiny[8];
  WheelSpeedManager_Init();
  PhysicalWheelSpeed p=physical(-10.0F,UINT32_MAX-5U);
  WheelSpeedManager_Update(UINT32_MAX-5U,&p,NULL);
  int n=WheelSpeedManager_DebugLine(4U,line,sizeof(line));
  assert(n>0 && n<(int)sizeof(line));
  assert(strstr(line,"WHEEL,ts=4,seq=0,selected_ts=4294967290,selected_age=10,selected_valid=1,"));
  if(diagnostic_fixtures)fputs(line,stdout);
  /* A failed formatting attempt still consumes the generation sequence. */
  assert(WheelSpeedManager_DebugLine(5U,tiny,sizeof(tiny))>=(int)sizeof(tiny));
  n=WheelSpeedManager_DebugLine(6U,line,sizeof(line));
  assert(n>0 && n<(int)sizeof(line) && strstr(line,",seq=2,"));
  assert(strstr(line,",selected_age=12,selected_valid=1,"));
  if(diagnostic_fixtures)fputs(line,stdout);
  WheelSpeedManager_Update(7U,NULL,NULL);
  n=WheelSpeedManager_DebugLine(8U,line,sizeof(line));
  assert(n>0 && n<(int)sizeof(line));
  assert(strstr(line,",seq=3,selected_ts=4294967295,selected_age=4294967295,selected_valid=0,"));
  if(diagnostic_fixtures)fputs(line,stdout);
  WheelSpeedManager_Init();
  n=WheelSpeedManager_DebugLine(0U,line,sizeof(line));
  assert(n>0 && n<(int)sizeof(line) && strstr(line,"WHEEL,ts=0,seq=0,"));
  if(diagnostic_fixtures)fputs(line,stdout);
  WheelSpeedData snap;float gnss;uint8_t valid;uint32_t seq;
  WheelSpeedManager_SetSlipContext(3.125F,1,0,1);
  WheelSpeedManager_DiagnosticSnapshot(&snap,&gnss,&valid,&seq);
  assert(seq==1 && gnss==3.125F && valid==1 && !snap.valid);
  WheelSpeedManager_DiagnosticSnapshot(&snap,&gnss,&valid,&seq);assert(seq==2);
}

int main(int argc,char **argv)
{
  (void)argv;diagnostic_fixtures=argc>1;
  test_wheel_diagnostic();
  test_imu(); test_wheel_manager(); test_can(); test_slip_is_scoped_to_selected_wheel(); test_bad_doppler_does_not_poison_wheel();
  puts("sensor regressions: IMU validity/recovery, wheel slip/fallback, CAN parser/IRQ/fault gates passed");
  return 0;
}

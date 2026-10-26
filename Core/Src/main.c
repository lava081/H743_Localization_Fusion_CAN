/* USART1 canonical contract (workspace root):
 * yinxicar-tree-support-main/protocol/h743/v3/h743.proto.
 * Generated typed payload/codec: App/protocol/wire_schema_generated.h, wire_pb_codec.c. */
#include "main.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "soft_uart_imu2.h"
#include "navigation_protocol.h"
#include "fusion_pipeline.h"
#include "fusion_nav_config.h"
#include "fusion_output.h"
#include "fusion_output_config.h"
#include "runtime_budget.h"
#include "runtime_tx_generation.h"
#include "pps_pa15.h"
#include "telemetry_v3.h"
#include "wire_session.h"
#include "boot_nonce.h"
#include "mcu_time_ref.h"
#include "gnss_time_decode.h"
#include "gnss_time_config.h"
#include "gnss_correction_relay.h"
#include "gnss_relay_wire.h"
#include "gnss_tx_guard.h"
#include "uart_rx_recovery.h"
#include "fusion_debug.h"
#include "chassis_can.h"
#include "physical_wheel_speed.h"
#include "wheel_speed_manager.h"
#include "../../App/localization/localization_protocol.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static void Dual_Gnss_Report(uint32_t now);


#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define IMU_BAUD_RATE 115200U
#define WHEEL_DEBOUNCE_MS 2U
#define WHEEL_STABLE_SAMPLES 3U /* 1 kHz samples: first observation plus 2 ms stable */
#define WHEEL_TIMEOUT_MS 500U
#define REPORT_PERIOD_MS 500U

UART_HandleTypeDef huart1,huart2,huart3,huart8,huart6; DMA_HandleTypeDef hdma_usart1_rx,hdma_usart2_rx,hdma_usart3_rx,hdma_uart8_rx,hdma_usart6_rx;
volatile uint32_t hardfault_pc,hardfault_lr;
volatile uint32_t usart6_total_rx,uart8_total_rx,uart8_rx_bytes,imu2_frame_ok; volatile uint16_t usart6_dma_pos,uart8_dma_pos;
volatile uint16_t uart8_last_ndtr; volatile uint32_t uart8_consume_count; static uint32_t fusion_skipped, wheel_skipped, localization_skipped, report_skipped;
static uint32_t rx_budget_hits, rx_overruns, loop_max_cycles, fusion_max_cycles, dwt_invalid;
static volatile uint32_t rx_turns[3];
static uint32_t rx_consumed[3], rx_poll_ms[3];
static uint8_t rx_seen[3],rx_resync[3];
/* RAM-only diagnostics: HOST, IMU, GNSS_A, GNSS_B. Root may read by ELF symbol. */
runtime_rx_diagnostics_t uart_rx_diagnostics[4];
volatile uint32_t uart_rx_cache_ccr;
static volatile uint8_t uart_recovery_pending;
static uart_rx_recovery_t sensor_rx_recovery[3];
enum { RX_ABORT_IDLE, RX_ABORT_DMA_WAIT, RX_ABORT_DMA_DONE, RX_ABORT_UART_WAIT };
static volatile uint8_t sensor_rx_abort_phase[3];
volatile uint32_t g_boot_fault_code=0U; volatile uint32_t g_boot_hal_status=0U; volatile uint32_t g_boot_dma_error=0U; FDCAN_HandleTypeDef hfdcan1,hfdcan2; TIM_HandleTypeDef htim3; IWDG_HandleTypeDef hiwdg1;
static PhysicalWheelSpeed physical_wheels; static WheelSpeedData wheel_speed;
typedef struct{volatile uint32_t total,last_ms,period_ms,raw_fall,raw_rise,reject_width,reject_debounce,duplicate_irq;uint32_t previous_total;uint8_t stable_high,last_level,high_samples,low_samples;}wheel_counter_t;
static wheel_counter_t wheel_left,wheel_right; static uint8_t imu_dma[256],f9p_a_dma[1024],f9p_b_dma[1024]; 
static runtime_tx_queue_t tx_queue;
static runtime_tx_generation_t tx_generation;
static runtime_probe_pending_t tx_probe;
static volatile uint8_t tx_busy, tx_done, tx_error;
static uint32_t tx_started_ms;
static uint32_t heading_frame_seq;
static wire_session_t wire_session;
static mcu_time_ref_t mcu_reference;
static gnss_time_config_t gnss_time_configuration;
static gnss_correction_relay_t gnss_correction_relay;
static gnss_relay_wire_t gnss_relay_wire;
static int Relay_Wire_Send(uint8_t,const uint8_t *,size_t,uint32_t,uint8_t,void *);
static uint8_t inflight_probe_valid;
static uint32_t inflight_probe_id;
static uint64_t inflight_probe_m2;
static gnss_tx_guard_t gnss_tx_guard;
static int Gnss_Tx_Abort(uint8_t,void *);
static void Gnss_Time_Observer(f9p_id_t,uint8_t,uint8_t,const uint8_t *,uint16_t,uint64_t,uint8_t,uint32_t);
static int Gnss_Config_Send(const uint8_t *,size_t,void *);
static void Gnss_Support_Service(uint64_t);
static int Gnss_Relay_Send(uint8_t,const uint8_t *,size_t,void *);
static uint32_t serviced_pps_sequence,serviced_overcapture;
static uint8_t serviced_pps_seen;
static telemetry_v3_clock_snapshot_t evaluation_reference;
static uint32_t timed_reference_degraded; /* RAM audit: LOC still emitted without absolute qualification. */
static uint8_t suppress_inflight_completion;
static uint8_t counter_observed;
static uint64_t previous_counter_us;
static uint32_t previous_counter_ms;
static void Time_Core_Service(uint32_t now);
static void Evaluation_Clock(fusion_timing_snapshot_t *);
static int Gnss_Measurement_Clock(unsigned,uint32_t,uint64_t,uint64_t *);
static FusionPose_t pending_timed_pose;
static uint32_t pending_loc_sequence,pending_head_sequence;
static __attribute__((noinline)) size_t Timed_State_Encode(uint8_t *,size_t);
static uint8_t uart1_rx_dma[RUNTIME_UART_RX_DMA_BYTES],uart1_rx_seen,uart1_rx_resync;
_Static_assert(RUNTIME_UART_RX_DMA_BYTES<=UINT16_MAX,"HAL DMA length must fit uint16");
static volatile uint8_t uart1_rx_ready;
static volatile uint32_t uart1_rx_turns;
static volatile uint8_t uart1_rx_error,uart1_rx_aborting;
static uint32_t uart1_rx_consumed,uart1_rx_retry_ms;
static uint64_t uart1_rx_poll_us;
static wire_v3_stream_t probe_stream;
static uint8_t can_boot_status;
static void Probe_Consume(uint32_t now);
static void Hello_Report(void);
static void Gnss_Config_Audit_Report(uint32_t);
static void Heading_Diag_Report(void);
#define REPORT_WIRE_BOUND(kind) (WIRE_PAYLOAD_##kind##_BYTES+WIRE_V3_HEADER_BYTES+WIRE_V3_CRC_BYTES+8U)
static int Report_Ready(size_t bytes)
{ return !tx_generation.pending && runtime_tx_report_ready(&tx_queue,bytes,HAL_GetTick()); }
static int Wire_Send(uint8_t kind,const uint8_t *payload,size_t length,wire_v3_header_t header,int urgent);
/* Each typed generation consumes its per-kind sequence before validation. */
#define WIRE_REPORT(kind,name,value) do { \
  wire_v3_header_t h=wire_session_header(&wire_session,WIRE_KIND_##kind,pps_pa15_clock_us()); \
  uint8_t bytes[WIRE_PAYLOAD_##kind##_BYTES]; \
  size_t length=wire_schema_encode_##name(bytes,sizeof(bytes),&(value)); \
  Wire_Send(WIRE_KIND_##kind,bytes,length,h,0); \
} while(0)

static volatile uint32_t usart1_tx_error;

static void Wheel_Report(uint32_t);static void SystemClock_Config(void);static void GPIO_Init(void);static void DMA_Init(void);static void UART_Init(UART_HandleTypeDef*,USART_TypeDef*,uint32_t);static void IWDG_Init(void);static void IMU_Consume(uint32_t);static void F9P_Consume(f9p_id_t,uint32_t);static void F9P_Diag_Report(uint32_t);static void RTK_Diag_Report(uint32_t);static void Wheel_Sample_1ms(uint32_t);static void Localization_Report(void);

/* Queue ownership stays in main; ISR never copies payloads or starts a retry. */
static __attribute__((noinline)) void USART1_TxService(uint32_t now)
{
  if (tx_busy && (tx_done || tx_error)) {
    if (tx_error) (void)HAL_UART_AbortTransmit_IT(&huart1);
    if(!suppress_inflight_completion && !tx_error) {
      uint8_t kind=tx_queue.slots[tx_queue.tail].kind;
      uint8_t prefix=tx_queue.slots[tx_queue.tail].prefix_kind;
      if(prefix)wire_session_tx_completed(&wire_session,prefix);
      wire_session_tx_completed(&wire_session,kind);
      if(kind==WIRE_KIND_PROBE_REPLY && inflight_probe_valid)
        wire_session_probe_delivered(&wire_session,inflight_probe_id,inflight_probe_m2);
    }
    if(!tx_error && !suppress_inflight_completion)
      runtime_tx_generation_completed(&tx_generation,&tx_queue.slots[tx_queue.tail],pps_pa15_clock_us());
    suppress_inflight_completion=0;inflight_probe_valid=0;
    runtime_tx_complete(&tx_queue, !tx_error);
    tx_busy = tx_done = tx_error = 0U;
  }
  if (tx_busy && (uint32_t)(now - tx_started_ms) > 200U) {
    /* IT abort only, never a polling transmit. Driver WCET is a bench item. */
    (void)HAL_UART_AbortTransmit_IT(&huart1);
    runtime_tx_complete(&tx_queue, 0);
    tx_busy = tx_done = tx_error = 0U;
    suppress_inflight_completion=0;inflight_probe_valid=0;
    usart1_tx_error++;
  }
  runtime_probe_admit(&tx_probe,&tx_queue,now);
  runtime_tx_generation_admit(&tx_generation,&tx_queue,now);
  if (!tx_busy) {
    const runtime_tx_slot_t *slot = runtime_tx_front(&tx_queue, now);
    if (slot) {
      inflight_probe_valid=0;
      runtime_tx_slot_t *mutable=(runtime_tx_slot_t *)(void *)slot;
      uint64_t start_us=pps_pa15_clock_us();
      if(!runtime_tx_generation_start(&tx_generation,slot,start_us)) {
        tx_queue.stale_drops++;runtime_tx_complete(&tx_queue,0);return;
      }
      if(slot->kind==WIRE_KIND_PROBE_REPLY) {
        if(!runtime_probe_encode_head(mutable,pps_pa15_clock_us(),&inflight_probe_id,&inflight_probe_m2)) {
          tx_queue.stale_drops++;runtime_tx_complete(&tx_queue,0);return;
        }
        inflight_probe_valid=1;
      }
      tx_done = tx_error = 0U;
      runtime_tx_mark_started(&tx_queue);
      tx_started_ms = now;
      tx_busy = 1U;
      if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)slot->data, slot->length) != HAL_OK) {
        (void)HAL_UART_AbortTransmit_IT(&huart1);
        tx_busy = 0U;
        runtime_tx_complete(&tx_queue, 0);
        usart1_tx_error++;
      }
    }
  }
}





static void Localization_Report(void)
{
  uint32_t heading_seq=heading_frame_seq++;
  FusionPose_t p;
  float hi,hd,he,hf;uint8_t hv,hc;uint32_t ha;const char *hs;
  if(!Fusion_GetPose(&p))return;
  fusion_heading_diag(&hi,&hd,&hv,&hc,&ha,&he,&hf,&hs);
  wire_payload_localization_t loc;
  telemetry_v3_localization(&loc,&p,hd,hv,hf);
  pending_loc_sequence=wire_session.sequence[WIRE_KIND_LOCALIZATION];
  pending_head_sequence=wire_session.sequence[WIRE_KIND_HEADING_FUSION];
  wire_v3_header_t lh=wire_session_header(&wire_session,WIRE_KIND_LOCALIZATION,pps_pa15_clock_us());
  wire_v3_header_t hh=wire_session_header(&wire_session,WIRE_KIND_HEADING_FUSION,pps_pa15_clock_us());
  wire_v3_header_t th=wire_session_header(&wire_session,WIRE_KIND_TIMED_STATE,pps_pa15_clock_us());
  wire_v3_header_t rh=wire_session_header(&wire_session,WIRE_KIND_CLOCK_REF,pps_pa15_clock_us());
  wire_payload_heading_fusion_t head={.ts=p.timestamp_ms,.seq=heading_seq,
    .imu=hi,.dual=hd,.dual_valid=hv,.dual_carr=hc,.dual_age=ha,.error=he,
    .fused=p.fused_heading_valid?hf:NAN,.source=telemetry_v3_heading_source(hs)};
  pending_timed_pose=p;
  uint8_t lp[WIRE_PAYLOAD_LOCALIZATION_BYTES],hp[WIRE_PAYLOAD_HEADING_FUSION_BYTES],tp[WIRE_PAYLOAD_TIMED_STATE_BYTES];
  uint8_t lw[RUNTIME_REF_LOC_WIRE_BYTES],hw[RUNTIME_HEAD_WIRE_BYTES],tw[RUNTIME_TIMED_WIRE_BYTES];
  size_t nr=telemetry_v3_clock_prefix(&evaluation_reference,&mcu_reference,&pending_timed_pose.timing,&rh,lw,RUNTIME_CLOCK_REF_WIRE_BYTES);
  if(!nr)timed_reference_degraded++;
  size_t nl=wire_schema_encode_localization(lp,sizeof(lp),&loc);
  size_t nh=wire_schema_encode_heading_fusion(hp,sizeof(hp),&head);
  size_t nt=Timed_State_Encode(tp,sizeof(tp));
  nl=nl?wire_v3_encode(lw+nr,sizeof(lw)-nr,&lh,lp,nl):0;
  if(nl)nl+=nr;
  nh=nh?wire_v3_encode(hw,sizeof(hw),&hh,hp,nh):0;
  nt=nt?wire_v3_encode(tw,sizeof(tw),&th,tp,nt):0;
  /* Frozen exact REF -> LOC share one physical TX, then TIMED and HEAD.
   * Finite961B/three slots; the fourth remains available for urgent probes.
   * Missing/mismatched REF explicitly dequalifies TIMED, never hides LOC. */
  (void)runtime_tx_generation_offer(&tx_generation,&tx_queue,lw,nl,tw,nt,hw,nh,HAL_GetTick(),nr?WIRE_KIND_CLOCK_REF:0);
}

static void UART_Recover(void);
static void Runtime_Report(uint32_t now)
{
  wire_payload_runtime_diag_t v={.ts=now,.protocol=2,.build=FUSION_BUILD_ID,
    .tx_ok=tx_queue.completed,.tx_full=tx_queue.full_drops,.tx_stale=tx_queue.stale_drops,
    .tx_rate=tx_queue.rate_drops,.tx_invalid=tx_queue.invalid_drops,.tx_error=tx_queue.errors,
    .tx_age_max=tx_queue.max_start_age_ms,.fusion_skip=fusion_skipped,.wheel_skip=wheel_skipped,
    .loc_skip=localization_skipped,.report_skip=report_skipped,.rx_budget=rx_budget_hits,
    .rx_overrun=rx_overruns,.loop_us_max=loop_max_cycles/(SystemCoreClock/1000000U),
    .fusion_us_max=fusion_max_cycles/(SystemCoreClock/1000000U),.dwt_invalid=dwt_invalid,
    .debug_build=FUSION_FAULT_INJECTION_ENABLE};
  WIRE_REPORT(RUNTIME_DIAG,runtime_diag,v);
}
static void Time_Report(void)
{
  pps_time_snapshot_t p;wire_payload_time_diag_t v;
  pps_pa15_snapshot(&p);telemetry_v3_time(&v,&p);
  WIRE_REPORT(TIME_DIAG,time_diag,v);
}
static void Navigation_Report(uint32_t now)
{
  FusionPose_t p;wire_payload_nav_diag_t v;
  if(!Fusion_GetPose(&p))return;
  telemetry_v3_navigation(&v,now,fusion_navigation_diag(),fusion_pipeline_output(),
    &wheel_speed,&p,yb_mra02_stats(),fusion_debug_mask());
  WIRE_REPORT(NAV_DIAG,nav_diag,v);
}

int main(void)
{
  uint8_t can_available = 0U;
  HAL_Init(); SystemClock_Config();
  /* Bounded hardware entropy startup precedes DMA/interrupt-driven sensors;
   * it cannot consume their RX buffers or postpone an active fusion cycle. */
  uint8_t nonce[16];uint8_t nonce_valid=boot_nonce_generate(nonce);
  GPIO_Init(); DMA_Init();
  uart_rx_cache_ccr=SCB->CCR; /* D-cache is not enabled by this application. */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT=0U; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  pps_pa15_init();
  if(pps_pa15_clock_ready()) {
    PhysicalWheelSpeed_SetClock(pps_pa15_clock_us);Vehicle_CAN_State_SetClock(pps_pa15_clock_us);
  }
  if (PhysicalWheelSpeed_Init() != HAL_OK) Error_Handler();
  WheelSpeedManager_Init();
  UART_Init(&huart1, USART1, RUNTIME_UART_BAUD);
  runtime_tx_init(&tx_queue, HAL_GetTick());
  UART_Init(&huart2, USART2, 115200U);
  UART_Init(&huart3, USART3, 115200U);
  UART_Init(&huart6, USART6, IMU_BAUD_RATE);
  IWDG_Init();
#if FUSION_IMU2_SOFT_UART_ENABLE
  imu2_soft_uart_init();
#endif
  yb_mra02_init(); fusion_debug_init(); fusion_pipeline_init();
  can_available = (chassis_can_init(&hfdcan1, &hfdcan2) == 0U);
  can_boot_status=can_available?1U:2U;
  __HAL_UART_CLEAR_FLAG(&huart6, UART_CLEAR_OREF|UART_CLEAR_NEF|UART_CLEAR_PEF|UART_CLEAR_FEF);
  rx_seen[0]=1;rx_poll_ms[0]=HAL_GetTick();
  if (HAL_UART_Receive_DMA(&huart6, imu_dma, sizeof(imu_dma)) != HAL_OK) Error_Handler();
  zed_f9p_init();
  mcu_time_ref_init(&mcu_reference,1);gnss_time_decode_init();gnss_time_decode_bind(&mcu_reference);
  static const uint8_t moving_uid[5]={0x5d,0x4c,0xf2,0x49,0x58};
  static const uint8_t rover_uid[5]={0x59,0x4c,0x2a,0xcf,0x1c};
  gnss_relay_init(&gnss_correction_relay,Gnss_Relay_Send,0,moving_uid,rover_uid,pps_pa15_clock_us());
  /* Fixed temporary B-only observation: 180s ready delay, 120s RAM window. */
  gnss_relay_rtcm_observation_arm(&gnss_correction_relay);
  gnss_time_config_init(&gnss_time_configuration,Gnss_Config_Send,0,pps_pa15_clock_us());
  gnss_tx_guard_init(&gnss_tx_guard,&gnss_correction_relay,&gnss_time_configuration,Gnss_Tx_Abort,0);
  zed_f9p_set_observer(Gnss_Time_Observer);
  fusion_pipeline_set_time_interfaces(Evaluation_Clock,Gnss_Measurement_Clock);
  if(pps_pa15_clock_ready()){zed_f9p_set_clock(pps_pa15_clock_us);yb_mra02_set_clock(pps_pa15_clock_us);}
  rx_seen[1]=1;rx_poll_ms[1]=HAL_GetTick();
  if (HAL_UART_Receive_DMA(&huart2, f9p_a_dma, sizeof(f9p_a_dma)) != HAL_OK) Error_Handler();
  rx_seen[2]=1;rx_poll_ms[2]=HAL_GetTick();
  if (HAL_UART_Receive_DMA(&huart3, f9p_b_dma, sizeof(f9p_b_dma)) != HAL_OK) Error_Handler();
  wire_session_init(&wire_session,nonce,nonce_valid);
  gnss_relay_wire_init(&gnss_relay_wire,&gnss_correction_relay,&wire_session,Relay_Wire_Send,0,HAL_GetTick());
  wire_v3_stream_init(&probe_stream);
  uint64_t probe_arm_us=pps_pa15_clock_us();
  uart1_rx_ready=huart1.hdmarx && HAL_UART_Receive_DMA(&huart1,uart1_rx_dma,sizeof(uart1_rx_dma))==HAL_OK;
  uart1_rx_seen=uart1_rx_ready && pps_pa15_clock_ready();uart1_rx_poll_us=probe_arm_us;
  Hello_Report();
  uint32_t start = HAL_GetTick();
  uint32_t next_wheel=start+10U, next_fusion=start+10U, next_localization=start+50U;
  uint32_t next_wheel_report=start+15U, next_f9p=start+225U, next_rtk=start+325U;
  uint32_t next_time=start+725U, next_audit=start+525U, next_heading_diag=start+125U;
  uint32_t next_dual=start+425U, next_runtime=start+625U, next_alive=start+825U, next_nav=start+925U;
  for (;;) {
    uint32_t loop_tick=HAL_GetTick();
    uint32_t loop_began=DWT->CYCCNT;
    UART_Recover();
    uint32_t now = HAL_GetTick();
    USART1_TxService(now);
    Time_Core_Service(now);
    Probe_Consume(now);
    IMU_Consume(now); F9P_Consume(F9P_A, now); F9P_Consume(F9P_B, now);
    if(pps_pa15_clock_ready()) {
      uint64_t configuration_now=pps_pa15_clock_us();
      if(gnss_relay_config_can_service(&gnss_correction_relay))
        gnss_time_config_service(&gnss_time_configuration,configuration_now);
      uint8_t config_busy=gnss_time_configuration.awaiting || gnss_time_configuration.pending_action ||
        gnss_time_configuration.tx_active ||
        (gnss_time_configuration.status.state==GNSS_CONFIG_READY &&
          configuration_now>=gnss_time_configuration.next_action_us);
      gnss_relay_service(&gnss_correction_relay,configuration_now,config_busy);
      gnss_tx_guard_service(&gnss_tx_guard,configuration_now);
      Gnss_Support_Service(configuration_now);
      gnss_relay_wire_service(&gnss_relay_wire,configuration_now,HAL_GetTick());
    }
    UART_Recover(); /* An error interrupt during parsing must invalidate that parse. */
    now = HAL_GetTick();
    yb_mra02_poll(now); zed_f9p_poll(now); fusion_debug_poll(now);
    if (can_available) chassis_can_poll(now);
    if (runtime_due(now, &next_wheel, 10U, &wheel_skipped)) {
      PhysicalWheelSpeed_Update(now); PhysicalWheelSpeed_GetLatest(now, &physical_wheels);
      const imu_sample_t *imu=yb_mra02_latest();
      WheelSpeedManager_SetNavigationContext(now,zed_f9p_latest(F9P_A),zed_f9p_latest(F9P_B),imu);
      WheelSpeedManager_Update(now, &physical_wheels, chassis_can_latest());
      WheelSpeedManager_GetLatest(&wheel_speed); fusion_pipeline_set_wheel_speed(&wheel_speed);
    }
    if (runtime_due(now, &next_fusion, 10U, &fusion_skipped)) {
      uint32_t began_tick=HAL_GetTick();
      uint32_t began=DWT->CYCCNT;
      fusion_pipeline_step_100hz(now);
      uint32_t cycles=DWT->CYCCNT-began;
      if(runtime_cycle_sample_valid(cycles,HAL_GetTick()-began_tick,SystemCoreClock)) {
        if(cycles>fusion_max_cycles)fusion_max_cycles=cycles;
      } else dwt_invalid++;
    }
    if (runtime_due(now, &next_localization, 50U, &localization_skipped)) Localization_Report();
    /* Retain each nominal due while pressured, generate only with room.
     * No extra payload queue: at most one periodic diagnostic per loop.
     * runtime_due exposes skipped periods via report_skip after overload. */
    uint8_t report_generated=0;
#define DUE_REPORT(next,period,kind,call) do { \
    USART1_TxService(HAL_GetTick()); now=HAL_GetTick(); \
    runtime_report_roll_due(now,&next,period,&report_skipped); \
    if(!report_generated && Report_Ready(REPORT_WIRE_BOUND(kind)) && \
       runtime_due(now,&next,period,&report_skipped)) { call; report_generated=1; } \
} while(0)
    DUE_REPORT(next_wheel_report,50U,WHEEL,Wheel_Report(now));
    DUE_REPORT(next_heading_diag,1000U,HEADING_DIAG,Heading_Diag_Report());
    DUE_REPORT(next_f9p,1000U,F9P_DIAG,F9P_Diag_Report(now));
    DUE_REPORT(next_rtk,1000U,RTK_DIAG,RTK_Diag_Report(now));
    DUE_REPORT(next_dual,1000U,DUAL_GNSS,Dual_Gnss_Report(now));
    DUE_REPORT(next_audit,1000U,GNSS_CONFIG_AUDIT,Gnss_Config_Audit_Report(now));
    DUE_REPORT(next_runtime,1000U,RUNTIME_DIAG,Runtime_Report(now));
    DUE_REPORT(next_time,1000U,TIME_DIAG,Time_Report());
    DUE_REPORT(next_nav,1000U,NAV_DIAG,Navigation_Report(now));
    DUE_REPORT(next_alive,1000U,HELLO,Hello_Report());
#undef DUE_REPORT
    USART1_TxService(HAL_GetTick());
    (void)HAL_IWDG_Refresh(&hiwdg1);
    uint32_t loop_cycles=DWT->CYCCNT-loop_began;
    if(runtime_cycle_sample_valid(loop_cycles,HAL_GetTick()-loop_tick,SystemCoreClock)) {
      if(loop_cycles>loop_max_cycles)loop_max_cycles=loop_cycles;
    } else dwt_invalid++;
  }
}

static void Wheel_Report(uint32_t now)
{
  WheelSpeedData w;float gnss;uint8_t gnss_valid;uint32_t sequence;
  WheelSpeedManager_DiagnosticSnapshot(&w,&gnss,&gnss_valid,&sequence);
  wire_payload_wheel_t v={.ts=now,.seq=sequence,
    .selected_ts=w.valid?w.timestamp_ms:UINT32_MAX,
    .selected_age=w.valid?now-w.timestamp_ms:UINT32_MAX,.selected_valid=w.valid,
    .FL=w.physical_fl_mps,.FR=w.physical_fr_mps,.FL_VALID=w.physical_fl_valid,.FR_VALID=w.physical_fr_valid,
    .PHYSICAL=w.physical_vehicle_speed_mps,.CAN=w.can_vehicle_speed_mps,.CAN_VALID=w.can_valid,
    .GNSS_SPEED=gnss,.GNSS_SPEED_VALID=gnss_valid,.OUT=w.vehicle_speed_mps,.SRC=w.source,
    .SINGLE=w.single_wheel_mode,.LR_DELTA=w.lr_delta_mps,.LR_RATIO=w.lr_delta_ratio,
    .LR_MISMATCH=w.wheel_speed_mismatch,.PC_DELTA=w.physical_can_delta_mps,
    .PC_MISMATCH=w.physical_can_mismatch,.SLIP_SUSPECTED=w.slip_suspected,.SLIP_REASON=w.slip_reason};
  WIRE_REPORT(WHEEL,wheel,v);
}

static uint32_t UART_Produced(unsigned index, UART_HandleTypeDef *u, uint16_t size, uint32_t now,int *valid)
{
  *valid=0;
  uint32_t produced=rx_consumed[index];
  uint8_t stable=0U;
  uint32_t key=__get_PRIMASK(); __disable_irq();
  for (unsigned attempt=0U; attempt<3U; ++attempt) {
    uint32_t turns=rx_turns[index];
    uint32_t tc_before=__HAL_DMA_GET_FLAG(u->hdmarx,__HAL_DMA_GET_TC_FLAG_INDEX(u->hdmarx));
    uint32_t remaining=__HAL_DMA_GET_COUNTER(u->hdmarx);
    uint32_t tc_after=__HAL_DMA_GET_FLAG(u->hdmarx,__HAL_DMA_GET_TC_FLAG_INDEX(u->hdmarx));
    if(!runtime_dma_observation(turns,tc_before,remaining,tc_after,size,&produced))continue;
    stable=1U; break;
  }
  if (!key) __enable_irq();
  if (!stable) {
    rx_budget_hits++;rx_overruns++;rx_resync[index]=1;
    runtime_rx_record(&uart_rx_diagnostics[index+1U],RUNTIME_RX_SNAPSHOT_UNSTABLE,0,(uint64_t)now*1000U,(uint64_t)now*1000U);
    return rx_consumed[index];
  }
  *valid=1;
  if(rx_resync[index]){rx_consumed[index]=produced;rx_seen[index]=1;rx_poll_ms[index]=now;rx_resync[index]=0;
    if(!index)yb_mra02_context_init(&imu1_context);else zed_f9p_reset_stream(index==1U?F9P_A:F9P_B);
    return produced;
  }
  uint32_t count=produced-rx_consumed[index];
  /* Exact wrap counters plus a wall-time guard: a long IRQ/main stall may hide
   * multiple hardware wraps. Discard ambiguity instead of parsing stale bytes. */
  uint32_t max_poll_gap_ms=(uint32_t)size*10000U/115200U;
  if (count>=size || (rx_seen[index] && (uint32_t)(now-rx_poll_ms[index])>=max_poll_gap_ms)) {
    uint32_t reason=(count>=size?RUNTIME_RX_CAPACITY:0U) |
      ((rx_seen[index] && (uint32_t)(now-rx_poll_ms[index])>=max_poll_gap_ms)?RUNTIME_RX_POLL_GAP:0U);
    runtime_rx_record(&uart_rx_diagnostics[index+1U],reason,count,(uint64_t)rx_poll_ms[index]*1000U,(uint64_t)now*1000U);
    rx_consumed[index]=produced;
    if (!index) yb_mra02_context_init(&imu1_context);
    else zed_f9p_reset_stream(index==1U?F9P_A:F9P_B);
    rx_overruns++;
  }
  rx_poll_ms[index]=now; rx_seen[index]=1U;
  return produced;
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *u)
{
  if (u==&huart1) uart1_rx_turns++;
  else if (u==&huart6) rx_turns[0]++;
  else if (u==&huart2) rx_turns[1]++;
  else if (u==&huart3) rx_turns[2]++;
}
static uint16_t UART_CopyChunk(unsigned index, UART_HandleTypeDef *u, const uint8_t *buffer,
                               uint16_t capacity, uint8_t *scratch, uint16_t maximum, uint32_t now)
{
  (void)now;
  uint8_t precise=pps_pa15_clock_ready();
  uint64_t copy_before=precise?pps_pa15_clock_us():(uint64_t)HAL_GetTick()*1000U;
  int valid=0;uint32_t produced=UART_Produced(index,u,capacity,HAL_GetTick(),&valid);
  if(!valid)return 0U;
  uint32_t start=rx_consumed[index], available=produced-start;
  uint16_t count=available>maximum?maximum:(uint16_t)available;
  for (uint16_t i=0U;i<count;++i) scratch[i]=buffer[(start+i)%capacity];
  /* DMA continues during the copy. Validate the entire source interval after
   * copying; only stable private bytes are ever passed into a parser. */
  uint32_t after=UART_Produced(index,u,capacity,HAL_GetTick(),&valid);
  if(!valid || rx_consumed[index]!=start)return 0U;
  uint64_t copy_after=precise?pps_pa15_clock_us():(uint64_t)HAL_GetTick()*1000U;
  uint64_t sensor_guard=(uint64_t)((uint32_t)capacity*10000U/115200U)*1000U;
  if(!runtime_rx_copy_safe_limit(after,start,capacity,copy_before,copy_after,sensor_guard,&uart_rx_diagnostics[index+1U])) {
    rx_consumed[index]=after;rx_resync[index]=1;rx_overruns++;return 0U;
  }
  if (available>count) rx_budget_hits++;
  return count;
}
static void IMU_Consume(uint32_t now)
{
  uint32_t began=HAL_GetTick();
  if (!uart_rx_recovery_blocked(&sensor_rx_recovery[0])) {
    uint8_t scratch[128];
    uint16_t count=UART_CopyChunk(0U,&huart6,imu_dma,sizeof(imu_dma),scratch,sizeof(scratch),now);
    uint16_t i=0U;
    for (;i<count && (uint32_t)(HAL_GetTick()-began)<1U;++i) {
      yb_mra02_rx_byte(scratch[i],now);rx_consumed[0]++;usart6_total_rx++;
    }
    if(i<count)rx_budget_hits++;
    usart6_dma_pos=(uint16_t)(rx_consumed[0]%sizeof(imu_dma));
  }
  static uint32_t last_imu2_faults;
  imu2_soft_uart_stats_t imu2_stats;
  imu2_soft_uart_get_stats(&imu2_stats);
  uint32_t faults=imu2_stats.framing_errors+imu2_stats.fifo_overflows+imu2_stats.timer_errors;
  if (faults!=last_imu2_faults) {
    yb_mra02_context_init(&imu2_context);
    imu2_soft_uart_discard();
    last_imu2_faults=faults;
  }
  uint8_t su[64]; uint16_t sn=imu2_soft_uart_read(su,sizeof(su));
  for(uint16_t i=0U;i<sn;++i)yb_mra02_parse_byte(&imu2_context,su[i],now);
  yb_mra02_context_poll(&imu2_context,now);
  imu2_frame_ok=imu2_context.stats.valid_frame_count;
  imu2_state.sample=imu2_context.sample; imu2_state.state=imu2_context.sample.state;
}
static void F9P_Consume(f9p_id_t id, uint32_t now)
{
  UART_HandleTypeDef *u=id==F9P_A?&huart2:&huart3;
  uint8_t *buffer=id==F9P_A?f9p_a_dma:f9p_b_dma;
  unsigned index=id==F9P_A?1U:2U;
  if(uart_rx_recovery_blocked(&sensor_rx_recovery[index]))return;
  uint32_t began=HAL_GetTick();
  uint8_t scratch[256];
  uint16_t count=UART_CopyChunk(index,u,buffer,sizeof(f9p_a_dma),scratch,sizeof(scratch),now);
  uint16_t i=0U;
  for(;i<count && (uint32_t)(HAL_GetTick()-began)<1U;++i) {
    zed_f9p_rx_byte(id,scratch[i],now);rx_consumed[index]++;
  }
  if(i<count)rx_budget_hits++;
}


static void Dual_Gnss_Report(uint32_t now)
{
  const zed_f9p_stats_t *b=zed_f9p_stats(F9P_B);
  wire_payload_dual_gnss_t v={.count=b->nav_relposned_frames,.valid_count=b->relpos_last_valid_count,
    .current_rel_valid=b->relpos_valid,.current_heading_valid=b->heading_valid,.current_is_moving=b->is_moving,
    .current_carr=b->rel_carr_soln,.baseline_mm=b->last_valid_baseline_mm,
    .rel_heading_1e5deg=b->last_valid_rel_heading_1e5deg,.vehicle_heading_1e5deg=b->last_valid_vehicle_heading_1e5deg,
    .last_valid_carr=b->last_valid_carr,.age_ms=b->relpos_last_valid_count?now-b->last_valid_tick_ms:UINT32_MAX,
    .fresh=zed_f9p_heading_is_fresh(F9P_B,now),
    .raw_count=b->raw_relpos_count,.raw_flags=b->raw_relpos_flags,.raw_baseline_mm=b->raw_relpos_baseline_mm,
    .raw_rel_heading_1e5deg=b->raw_relpos_heading_1e5deg,.raw_acc_heading_1e5deg=b->raw_relpos_accuracy_1e5deg,
    .raw_itow_ms=b->raw_relpos_itow_ms,.raw_age_ms=b->raw_relpos_count?now-b->raw_relpos_received_ms:UINT32_MAX,
    .reject_reason=b->raw_relpos_reject_reason |
      ((b->raw_relpos_count && b->raw_relpos_accuracy_1e5deg>FUSION_DUAL_MAX_ACCURACY_1E5DEG)?ZED_RELPOS_REJECT_FUSION_ACCURACY:0U) |
      ((b->raw_relpos_count && (uint32_t)(now-b->raw_relpos_received_ms)>ZED_F9P_DATA_MAX_AGE_MS)?ZED_RELPOS_REJECT_STALE:0U)};
  WIRE_REPORT(DUAL_GNSS,dual_gnss,v);
}
/* One group each second, rotating A/B over all eight read-only groups.
 * Unknown/failed reads never claim values as valid configuration evidence. */
static void Gnss_Config_Audit_Report(uint32_t now)
{
  static uint8_t cursor;
  unsigned source=cursor%2U,group=cursor/2U;cursor=(uint8_t)((cursor+1U)%(2U*GNSS_AUDIT_GROUPS));
  const gnss_relay_receiver_t *r=&gnss_correction_relay.receiver[source];
  uint64_t tick=pps_pa15_clock_us(),received=r->audit_received_us[group];
  uint8_t valid=(r->audit_valid&(1U<<group))!=0;
  wire_payload_gnss_config_audit_t v={.source_id=(uint16_t)(10U+source),.source_epoch=r->source_epoch,
    .group=(uint8_t)group,.status=r->audit_status[group],
    .age_ms=received && tick>=received?(uint32_t)((tick-received)/1000U):UINT32_MAX,
    .valid_mask=valid?(uint8_t)((1U<<gnss_audit_key_counts[group])-1U):0U,
    .value0=r->audit_values[group][0],.value1=r->audit_values[group][1],
    .value2=r->audit_values[group][2],.value3=r->audit_values[group][3],
    .value4=r->audit_values[group][4],.value5=r->audit_values[group][5]};
  (void)now;WIRE_REPORT(GNSS_CONFIG_AUDIT,gnss_config_audit,v);
}
static void Heading_Diag_Report(void)
{
  fusion_heading_observation_t snapshot;fusion_heading_observation(&snapshot);
  wire_v3_header_t h=wire_session_header(&wire_session,WIRE_KIND_HEADING_DIAG,pps_pa15_clock_us());
  wire_payload_heading_diag_t v;telemetry_v3_heading_diag(&v,&snapshot,h.clock_us,mcu_reference.counter_epoch);
  uint8_t bytes[WIRE_PAYLOAD_HEADING_DIAG_BYTES];
  size_t n=wire_schema_encode_heading_diag(bytes,sizeof(bytes),&v);
  Wire_Send(WIRE_KIND_HEADING_DIAG,bytes,n,h,0);
}
static void RTK_Diag_Report(uint32_t now)
{
  const zed_f9p_stats_t *a=zed_f9p_stats(F9P_A),*b=zed_f9p_stats(F9P_B);
  wire_payload_rtk_diag_t v={.A_pvt=a->nav_pvt_frames,.A_fix=a->fix_type,.A_ok=a->gnss_fix_ok,
    .A_diff=a->diff_soln,.A_carr=a->carr_soln,.A_state=a->rtk_state,.A_age=now-a->last_pvt_ms,
    .B_pvt=b->nav_pvt_frames,.B_fix=b->fix_type,.B_ok=b->gnss_fix_ok,.B_diff=b->diff_soln,
    .B_carr=b->carr_soln,.B_state=b->rtk_state,.B_age=now-b->last_pvt_ms};
  WIRE_REPORT(RTK_DIAG,rtk_diag,v);
}
static void F9P_Diag_Report(uint32_t now)
{
  const zed_f9p_stats_t *a=zed_f9p_stats(F9P_A),*b=zed_f9p_stats(F9P_B);
  wire_payload_f9p_diag_t v={.A_BYTES=a->rx_bytes,.A_PVT=a->nav_pvt_frames,.A_ERR=a->uart_error_count,
    .A_RESTART=a->dma_restart_count,.A_AGE=now-a->last_rx_ms,.A_PVT_AGE=now-a->last_pvt_ms,
    .B_BYTES=b->rx_bytes,.B_PVT=b->nav_pvt_frames,.B_ERR=b->uart_error_count,.B_RESTART=b->dma_restart_count,
    .B_AGE=now-b->last_rx_ms,.B_PVT_AGE=now-b->last_pvt_ms,
    .A_HACC=a->nav_pvt_frames && (uint32_t)(now-a->last_pvt_ms)<=FUSION_GNSS_MAX_AGE_MS?a->h_acc_mm*0.001F:NAN,
    .B_HACC=b->nav_pvt_frames && (uint32_t)(now-b->last_pvt_ms)<=FUSION_GNSS_MAX_AGE_MS?b->h_acc_mm*0.001F:NAN,
    .A_SV=a->num_sv,.B_SV=b->num_sv};
  WIRE_REPORT(F9P_DIAG,f9p_diag,v);
}


static void Wheel_Update(wheel_counter_t*w,uint8_t level,uint32_t now){if(level!=w->last_level){if(level!=0U)w->raw_rise++;else w->raw_fall++;w->last_level=level;}if(level!=0U){w->low_samples=0U;if(w->stable_high!=0U)return;if(w->high_samples<WHEEL_STABLE_SAMPLES)w->high_samples++;if(w->high_samples<WHEEL_STABLE_SAMPLES)return;w->stable_high=1U;if(w->total!=0U&&(uint32_t)(now-w->last_ms)<WHEEL_DEBOUNCE_MS){w->reject_debounce++;return;}if(w->total!=0U)w->period_ms=now-w->last_ms;w->last_ms=now;w->total++;return;}if(w->stable_high==0U){if(w->high_samples!=0U){w->reject_width++;w->high_samples=0U;}return;}if(w->low_samples<WHEEL_STABLE_SAMPLES)w->low_samples++;if(w->low_samples>=WHEEL_STABLE_SAMPLES){w->stable_high=0U;w->high_samples=0U;w->low_samples=0U;}}
static void __attribute__((unused)) Wheel_Sample_1ms(uint32_t now){Wheel_Update(&wheel_left,(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET)?1U:0U,now);Wheel_Update(&wheel_right,(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_1)==GPIO_PIN_SET)?1U:0U,now);}
uint32_t wheel_left_pulses(void){return wheel_left.total;} uint32_t wheel_right_pulses(void){return wheel_right.total;} uint32_t wheel_left_rate(void){return wheel_left.period_ms?1000U/wheel_left.period_ms:0U;} uint32_t wheel_right_rate(void){return wheel_right.period_ms?1000U/wheel_right.period_ms:0U;}

static void SystemClock_Config(void){RCC_OscInitTypeDef o={0};RCC_ClkInitTypeDef c={0};HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)){}o.OscillatorType=RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;o.HSEState=RCC_HSE_ON;o.LSEState=RCC_LSE_ON;o.PLL.PLLState=RCC_PLL_ON;o.PLL.PLLSource=RCC_PLLSOURCE_HSE;o.PLL.PLLM=5;o.PLL.PLLN=160;o.PLL.PLLP=2;o.PLL.PLLQ=4;o.PLL.PLLR=2;o.PLL.PLLRGE=RCC_PLL1VCIRANGE_2;o.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;o.PLL.PLLFRACN=0;if(HAL_RCC_OscConfig(&o)!=HAL_OK)Error_Handler();c.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_D1PCLK1|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1;c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;c.SYSCLKDivider=RCC_SYSCLK_DIV1;c.AHBCLKDivider=RCC_HCLK_DIV2;c.APB3CLKDivider=RCC_APB3_DIV2;c.APB1CLKDivider=RCC_APB1_DIV2;c.APB2CLKDivider=RCC_APB2_DIV2;c.APB4CLKDivider=RCC_APB4_DIV2;if(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_4)!=HAL_OK)Error_Handler();RCC_PeriphCLKInitTypeDef pclk={0};pclk.PeriphClockSelection=RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_FDCAN;pclk.FdcanClockSelection=RCC_FDCANCLKSOURCE_PLL2;pclk.PLL2.PLL2M=5U;pclk.PLL2.PLL2N=64U;pclk.PLL2.PLL2P=8U;pclk.PLL2.PLL2Q=4U;pclk.PLL2.PLL2R=2U;pclk.PLL2.PLL2RGE=RCC_PLL2VCIRANGE_2;pclk.PLL2.PLL2VCOSEL=RCC_PLL2VCOWIDE;pclk.PLL2.PLL2FRACN=0U;pclk.AdcClockSelection=RCC_ADCCLKSOURCE_PLL2;if(HAL_RCCEx_PeriphCLKConfig(&pclk)!=HAL_OK){g_boot_fault_code=0xDA08U;g_boot_hal_status=HAL_ERROR;Error_Handler();}}
static void GPIO_Init(void){GPIO_InitTypeDef g={0};__HAL_RCC_GPIOA_CLK_ENABLE();g.Pin=GPIO_PIN_2;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOA,&g);}
static void DMA_Init(void){__HAL_RCC_DMA1_CLK_ENABLE();HAL_NVIC_SetPriority(DMA1_Stream0_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);HAL_NVIC_SetPriority(DMA1_Stream1_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);HAL_NVIC_SetPriority(DMA1_Stream2_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);HAL_NVIC_SetPriority(DMA1_Stream3_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);HAL_NVIC_SetPriority(DMA1_Stream4_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);HAL_NVIC_SetPriority(DMA1_Stream5_IRQn,6,0);HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);}
static void UART_Init(UART_HandleTypeDef*u,USART_TypeDef*i,uint32_t baud){u->Instance=i;u->Init.BaudRate=baud;u->Init.WordLength=UART_WORDLENGTH_8B;u->Init.StopBits=UART_STOPBITS_1;u->Init.Parity=UART_PARITY_NONE;u->Init.Mode=UART_MODE_TX_RX;u->Init.HwFlowCtl=UART_HWCONTROL_NONE;u->Init.OverSampling=UART_OVERSAMPLING_16;u->Init.OneBitSampling=UART_ONE_BIT_SAMPLE_DISABLE;u->Init.ClockPrescaler=UART_PRESCALER_DIV1;if(HAL_UART_Init(u)!=HAL_OK){g_boot_hal_status=HAL_ERROR;g_boot_fault_code=(i==USART2)?0xE202U:((i==USART3)?0xE303U:((i==USART6)?0xE606U:((i==UART8)?0xE808U:0xE101U)));Error_Handler();}}
static void IWDG_Init(void){hiwdg1.Instance=IWDG1;hiwdg1.Init.Prescaler=IWDG_PRESCALER_64;hiwdg1.Init.Window=4095;hiwdg1.Init.Reload=2000;if(HAL_IWDG_Init(&hiwdg1)!=HAL_OK)Error_Handler();}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *u)
{
  if (u == &huart1 && tx_busy) tx_done = 1U;
  else if(u==&huart2 || u==&huart3) {
    gnss_tx_guard_complete(&gnss_tx_guard,u==&huart2?0:1,1);
  }
}
void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *u)
{
  if(u==&huart2 || u==&huart3) {
    gnss_tx_guard_complete(&gnss_tx_guard,u==&huart2?0:1,0);
  }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u)
{
  uint8_t mask=0U;
  if (u == &huart1) { if (tx_busy) tx_error=1U; usart1_tx_error++;uart1_rx_error=1U; }
  else if (u == &huart6) mask=1U;
  else if(u==&huart2 || u==&huart3) {
    mask=u==&huart2?2U:4U;
    /* RX ORE/FE/DMA errors do not stop an IT TX. Keep its buffer immutable
     * until the separate TC/abort-complete callback; source reset is below. */
  }
  if(mask) {
    uint32_t key=__get_PRIMASK();__disable_irq();
    uart_recovery_pending|=mask;
    unsigned index=mask==1U?0U:(mask==2U?1U:2U);
    uart_rx_recovery_request(&sensor_rx_recovery[index],u->ErrorCode);
    if(!key)__enable_irq();
  }
}
static UART_HandleTypeDef *Sensor_UART(unsigned index)
{return index==0U?&huart6:(index==1U?&huart2:&huart3);}
static void Sensor_Rx_Discontinue(void *context)
{
  unsigned index=(unsigned)(uintptr_t)context;
  if(!index) {usart6_dma_pos=0;yb_mra02_context_init(&imu1_context);}
  else {
    f9p_id_t id=index==1U?F9P_A:F9P_B;
    ((zed_f9p_stats_t *)zed_f9p_stats(id))->uart_error_count++;
    zed_f9p_reset_stream(id);
  }
}
static void Sensor_Rx_DmaAbortComplete(DMA_HandleTypeDef *dma)
{
  UART_HandleTypeDef *u=(UART_HandleTypeDef *)dma->Parent;
  unsigned index=u==&huart6?0U:(u==&huart2?1U:2U);
  if((u==&huart6 || u==&huart2 || u==&huart3) && u->hdmarx==dma &&
      sensor_rx_abort_phase[index]==RX_ABORT_DMA_WAIT)
    sensor_rx_abort_phase[index]=RX_ABORT_DMA_DONE;
}
static int Sensor_Rx_Abort(void *context)
{
  unsigned index=(unsigned)(uintptr_t)context;
  UART_HandleTypeDef *u=Sensor_UART(index);
  if(sensor_rx_abort_phase[index]!=RX_ABORT_IDLE)return HAL_BUSY;
  /* Preserve an abort already owned by the HAL error path. Its callback may
   * still publish the error; replacing it would lose that ownership. */
  if(u->hdmarx && HAL_DMA_GetState(u->hdmarx)==HAL_DMA_STATE_ABORT)return HAL_BUSY;
  /* HAL's RX abort skips DMA when DMAR is already clear. Stop that orphan
   * through its own nonblocking RX DMA API first; never touch TX or HAL locks. */
  if(!(u->Instance->CR3 & USART_CR3_DMAR) && u->hdmarx &&
      HAL_DMA_GetState(u->hdmarx)==HAL_DMA_STATE_BUSY) {
    sensor_rx_abort_phase[index]=RX_ABORT_DMA_WAIT;
    u->hdmarx->XferAbortCallback=Sensor_Rx_DmaAbortComplete;
    int status=(int)HAL_DMA_Abort_IT(u->hdmarx);
    if(status!=HAL_OK && sensor_rx_abort_phase[index]==RX_ABORT_DMA_WAIT)
      sensor_rx_abort_phase[index]=RX_ABORT_IDLE;
    return sensor_rx_abort_phase[index]==RX_ABORT_DMA_DONE?HAL_OK:status;
  }
  sensor_rx_abort_phase[index]=RX_ABORT_UART_WAIT;
  int status=(int)HAL_UART_AbortReceive_IT(u);
  if(status!=HAL_OK && sensor_rx_abort_phase[index]==RX_ABORT_UART_WAIT)
    sensor_rx_abort_phase[index]=RX_ABORT_IDLE;
  return status;
}
static void Sensor_Rx_AbortPoll(unsigned index)
{
  if(sensor_rx_abort_phase[index]!=RX_ABORT_DMA_DONE)return;
  UART_HandleTypeDef *u=Sensor_UART(index);
  /* A genuine DMA completion must also prove quiescence before handing the
   * UART state back to its HAL. ISR callbacks only publish the phase scalar. */
  if(HAL_DMA_GetState(u->hdmarx)!=HAL_DMA_STATE_READY ||
      u->hdmarx->Lock!=HAL_UNLOCKED || (((DMA_Stream_TypeDef *)u->hdmarx->Instance)->CR & DMA_SxCR_EN))return;
  sensor_rx_abort_phase[index]=RX_ABORT_UART_WAIT;
  /* This repository's HAL always returns HAL_OK and either calls back now or
   * arranges the RX DMA callback. Keep a pending operation pending. */
  (void)HAL_UART_AbortReceive_IT(u);
}
static int Sensor_Rx_Ready(void *context)
{
  UART_HandleTypeDef *u=Sensor_UART((unsigned)(uintptr_t)context);
  return u->RxState==HAL_UART_STATE_READY && u->hdmarx &&
    HAL_DMA_GetState(u->hdmarx)==HAL_DMA_STATE_READY && u->hdmarx->Lock==HAL_UNLOCKED &&
    !(((DMA_Stream_TypeDef *)u->hdmarx->Instance)->CR & DMA_SxCR_EN) &&
    !(u->Instance->CR3 & USART_CR3_DMAR);
}
static int Sensor_Rx_Start(void *context)
{
  unsigned index=(unsigned)(uintptr_t)context;UART_HandleTypeDef *u=Sensor_UART(index);
  uint8_t *buffer=index==0U?imu_dma:(index==1U?f9p_a_dma:f9p_b_dma);
  uint16_t size=index==0U?sizeof(imu_dma):sizeof(f9p_a_dma);
  /* Prior DMA is proven quiescent. Reset consumer counters before a new DMA
   * may produce bytes, without invalidating the source again on every retry. */
  rx_turns[index]=rx_consumed[index]=0;rx_seen[index]=1;rx_poll_ms[index]=HAL_GetTick();rx_resync[index]=0;
  __HAL_UART_CLEAR_FLAG(u,UART_CLEAR_OREF|UART_CLEAR_NEF|UART_CLEAR_PEF|UART_CLEAR_FEF);
  int status=(int)HAL_UART_Receive_DMA(u,buffer,size);
  if(status==HAL_OK && index)
    ((zed_f9p_stats_t *)zed_f9p_stats(index==1U?F9P_A:F9P_B))->dma_restart_count++;
  return status;
}
static void UART_Recover(void)
{
  uint32_t now=HAL_GetTick();
  for(unsigned index=0;index<3;index++) {
    Sensor_Rx_AbortPoll(index);
    uart_rx_recovery_t *r=&sensor_rx_recovery[index];
    uint32_t key=__get_PRIMASK();__disable_irq();
    uint8_t requested=r->requested,completed=r->completed;r->requested=r->completed=0;
    if(!key)__enable_irq();
    const uart_rx_recovery_ops_t ops={Sensor_Rx_Discontinue,Sensor_Rx_Abort,
      Sensor_Rx_Ready,Sensor_Rx_Start,(void *)(uintptr_t)index};
    uart_rx_recovery_service(r,now,requested,completed,&ops);
    key=__get_PRIMASK();__disable_irq();
    if(uart_rx_recovery_blocked(r))uart_recovery_pending|=(uint8_t)(1U<<index);
    else uart_recovery_pending&=(uint8_t)~(1U<<index);
    if(!key)__enable_irq();
  }
}
void Error_Handler(void){__disable_irq();for(;;){}}


static __attribute__((noinline)) int Wire_Send(uint8_t kind,const uint8_t *payload,size_t length,wire_v3_header_t header,int urgent)
{
  uint8_t encoded[WIRE_V3_ENCODED_CAPACITY];
  if(!length || kind!=header.kind){tx_queue.invalid_drops++;return 0;}
  size_t n=wire_v3_encode(encoded,sizeof(encoded),&header,payload,length);
  if(!n){tx_queue.invalid_drops++;return 0;}
  if(urgent)return runtime_tx_push_urgent_tagged(&tx_queue,encoded,n,HAL_GetTick(),kind);
  return runtime_tx_push_tagged(&tx_queue,encoded,n,HAL_GetTick(),kind==WIRE_KIND_LOCALIZATION,kind);
}
static int Relay_Wire_Send(uint8_t kind,const uint8_t *payload,size_t length,
  uint32_t request_id,uint8_t transaction,void *unused)
{
  (void)unused;
  uint32_t now=HAL_GetTick();USART1_TxService(now);
  size_t raw=length+WIRE_V3_HEADER_BYTES+WIRE_V3_CRC_BYTES;
  if(!Report_Ready(raw+raw/254U+2U))return 0;
  wire_v3_header_t h=wire_session_header(&wire_session,kind,pps_pa15_clock_us());
  if(transaction)h.attempt_sequence=request_id;
  return Wire_Send(kind,payload,length,h,0); /* probe alone owns urgent credit */
}
static void Hello_Report(void)
{
  wire_payload_hello_t v={.boot_valid=wire_session.boot_valid,.build=FUSION_BUILD_ID,
    .uart_baud=RUNTIME_UART_BAUD,.tick_hz=pps_pa15_clock_ready()?1000000U:0U,
    .capabilities=huart1.hdmarx?1U:0U,.clock_provenance=pps_pa15_clock_ready()?1U:0U,.init_status=can_boot_status};
  uint32_t uid[3]={HAL_GetUIDw0(),HAL_GetUIDw1(),HAL_GetUIDw2()};
  for(unsigned i=0;i<3;++i)wire_v3_write_u32(v.device_uid+4U*i,uid[i]);
  WIRE_REPORT(HELLO,hello,v);
}
static int Probe_Produced(uint32_t *result)
{
  uint32_t produced=uart1_rx_consumed;uint8_t stable=0;
  uint32_t key=__get_PRIMASK();__disable_irq();
  for(unsigned i=0;i<3;++i) {
    uint32_t turns=uart1_rx_turns;
    uint32_t tc=__HAL_DMA_GET_FLAG(huart1.hdmarx,__HAL_DMA_GET_TC_FLAG_INDEX(huart1.hdmarx));
    uint32_t remaining=__HAL_DMA_GET_COUNTER(huart1.hdmarx);
    uint32_t after=__HAL_DMA_GET_FLAG(huart1.hdmarx,__HAL_DMA_GET_TC_FLAG_INDEX(huart1.hdmarx));
    if(!runtime_dma_observation(turns,tc,remaining,after,sizeof(uart1_rx_dma),&produced))continue;
    stable=1;break;
  }
  if(!key)__enable_irq();
  if(!stable){
    rx_budget_hits++;rx_overruns++;uart1_rx_resync=1;
    runtime_rx_record(&uart_rx_diagnostics[0],RUNTIME_RX_SNAPSHOT_UNSTABLE,0,0,0);
    return 0;
  }
  *result=produced;return 1;
}
static uint32_t Probe_Read(uint8_t *scratch,uint16_t budget)
{
  uint64_t poll_us=pps_pa15_clock_us();
  uint32_t produced;
  if(!Probe_Produced(&produced)){wire_v3_stream_init(&probe_stream);return 0;}
  uint64_t poll_after_us=pps_pa15_clock_us();
  /* An untrusted snapshot or previously unavailable clock requires a stable
   * discard/anchor observation before any new bytes may be parsed. The anchor
   * remains seen: a later long gap must not bypass the capacity time guard. */
  uint8_t reanchor=uart1_rx_resync || !uart1_rx_seen;
  if(reanchor){uart1_rx_consumed=produced;uart1_rx_seen=0;uart1_rx_resync=0;
    wire_v3_stream_init(&probe_stream);}
  uint32_t previous_overruns=rx_overruns;
  uint32_t count=runtime_rx_batch_diagnosed(produced,&uart1_rx_consumed,poll_us,poll_after_us,&uart1_rx_poll_us,
    &uart1_rx_seen,sizeof(uart1_rx_dma),budget,&rx_overruns,&rx_budget_hits,&uart_rx_diagnostics[0]);
  if(rx_overruns!=previous_overruns){wire_v3_stream_init(&probe_stream);return 0;}
  if(reanchor)return 0;
  uint32_t start=uart1_rx_consumed;
  for(unsigned i=0;i<count;++i)scratch[i]=uart1_rx_dma[(start+i)%sizeof(uart1_rx_dma)];
  uint32_t after;
  if(!Probe_Produced(&after)){wire_v3_stream_init(&probe_stream);return 0;}
  uint64_t copy_after_us=pps_pa15_clock_us();
  if(!runtime_rx_copy_safe(after,start,sizeof(uart1_rx_dma),poll_us,copy_after_us,&uart_rx_diagnostics[0])) {
    uart1_rx_consumed=after;wire_v3_stream_init(&probe_stream);rx_overruns++;return 0;
  }
  uart1_rx_consumed+=count;return count;
}
static __attribute__((noinline)) void Probe_Consume(uint32_t now)
{
  if(!huart1.hdmarx)return; /* Optional probe DMA failure never stops fusion. */
  if(uart1_rx_aborting)return;
  if(uart1_rx_error) {
    gnss_relay_wire_reset(&gnss_relay_wire);
    wire_session.delivered.valid=wire_session.candidate.valid=0;
    uart1_rx_aborting=1;
    (void)HAL_UART_AbortReceive_IT(&huart1);
    return;
  }
  if(!uart1_rx_ready) {
    if((int32_t)(now-uart1_rx_retry_ms)<0)return;
    /* Restart RX only after nonblocking abort completion. */
    uart1_rx_turns=uart1_rx_consumed=0;uart1_rx_seen=0;uart1_rx_resync=0;uart1_rx_error=0;
    wire_v3_stream_init(&probe_stream);
    __HAL_UART_CLEAR_FLAG(&huart1,UART_CLEAR_OREF|UART_CLEAR_NEF|UART_CLEAR_PEF|UART_CLEAR_FEF);
    uint64_t arm_us=pps_pa15_clock_us();
    uart1_rx_ready=huart1.hdmarx && HAL_UART_Receive_DMA(&huart1,uart1_rx_dma,sizeof(uart1_rx_dma))==HAL_OK;
    uart1_rx_seen=uart1_rx_ready && pps_pa15_clock_ready();uart1_rx_poll_us=arm_us;
    uart1_rx_retry_ms=now+100U;
    if(!uart1_rx_ready)return;
  }
  if(!pps_pa15_clock_ready()) {
    /* Without the independent microsecond clock, modulo DMA wrap safety
     * cannot be established. Never label HAL milliseconds as microseconds. */
    uint32_t produced;if(Probe_Produced(&produced))uart1_rx_consumed=produced;
    uart1_rx_seen=0;
    wire_v3_stream_init(&probe_stream);return;
  }
  uint8_t scratch[64];uint32_t count=Probe_Read(scratch,sizeof(scratch));
  for(unsigned i=0;i<count;++i) {
    wire_v3_frame_t frame;
    /* Max127B fragment crosses healthy64B polls; capacity-derived8ms
     * guard still discards DMA ambiguity. No unrestricted774B input parsing. */
    if(wire_v3_stream_feed_bounded(&probe_stream,scratch[i],126U,&frame)) {
      uint64_t m2=pps_pa15_clock_us();
      Gnss_Support_Service(m2);
      if(gnss_relay_wire_consume(&gnss_relay_wire,&frame,m2))continue;
      if(frame.header.kind==WIRE_KIND_COARSE_UTC_SEED) {
        wire_payload_coarse_utc_seed_t seed;wire_probe_ledger_t ledger;
        gnss_time_config_phase_t phase=gnss_time_config_phase_evidence(&gnss_time_configuration,m2);
        if(wire_schema_decode_coarse_utc_seed(frame.payload,frame.payload_length,&seed) &&
            wire_session_seed_take(&wire_session,&frame,&seed,m2,mcu_reference.source_epoch,
              phase.configuration_epoch,&ledger)) {
          (void)mcu_time_ref_coarse_seed(&mcu_reference,m2,ledger.m2_us,seed.utc_lower_ns,
            seed.interval_width_ns,ledger.counter_epoch,ledger.source_epoch,ledger.config_epoch);
          gnss_time_decode_verify_label(m2);
        }
        continue;
      }
      wire_payload_probe_reply_t reply;
      uint8_t host_changed=wire_session.probe_seen && memcmp(wire_session.last_host_nonce,frame.header.boot_id,16);
      if(pps_pa15_clock_ready() && wire_session_probe(&wire_session,&frame,now,m2,&reply)) {
        if(host_changed) {
          mcu_time_ref_invalidate(&mcu_reference,MCU_TIME_REASON_SOURCE_RESET);
          gnss_relay_wire_reset(&gnss_relay_wire);
        }
        gnss_time_config_phase_t phase=gnss_time_config_phase_evidence(&gnss_time_configuration,m2);
        wire_session_probe_bind(&wire_session,mcu_reference.source_epoch,phase.configuration_epoch,m2);
        wire_v3_header_t header=wire_session_reply_header(&wire_session,frame.header.attempt_sequence);
        /* Internal fixed metadata only. Queue-head m3 and the sole
         * Protobuf/COBS encode happen when the frame can actually start. */
        (void)runtime_probe_offer(&tx_probe,&tx_queue,&header,&reply,HAL_GetTick());
      }
    }
  }
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *u)
{
  if(u==&huart1) {
    uart1_rx_ready=0;uart1_rx_error=0;uart1_rx_aborting=0;
  } else if(u==&huart6 || u==&huart2 || u==&huart3) {
    unsigned index=u==&huart6?0U:(u==&huart2?1U:2U);
    if(sensor_rx_abort_phase[index]==RX_ABORT_UART_WAIT) {
      sensor_rx_abort_phase[index]=RX_ABORT_IDLE;
      uart_rx_recovery_complete(&sensor_rx_recovery[index]);
    } else sensor_rx_recovery[index].unexpected_callbacks++;
  }
}

static void Time_Core_Service(uint32_t now)
{
  uint64_t current=pps_pa15_clock_us();
  Gnss_Support_Service(current);
  if(counter_observed && pps_pa15_clock_ready()) {
    uint64_t elapsed=current-previous_counter_us;
    uint64_t expected=(uint64_t)(uint32_t)(now-previous_counter_ms)*1000U;
    uint64_t difference=elapsed>expected?elapsed-expected:expected-elapsed;
    if(current<previous_counter_us || difference>3000U) {
      uint32_t next_epoch=mcu_reference.counter_epoch+1U;
      runtime_tx_purge_pending(&tx_queue);
      runtime_tx_generation_cancel(&tx_generation,&tx_queue);runtime_probe_cancel(&tx_probe,&tx_queue);
      gnss_relay_wire_reset(&gnss_relay_wire);
      suppress_inflight_completion=tx_busy;
      (void)wire_session_rotate_counter(&wire_session,next_epoch);
      mcu_time_ref_init(&mcu_reference,next_epoch);mcu_time_ref_invalidate(&mcu_reference,MCU_TIME_REASON_TIME_JUMP);
      gnss_time_decode_init();gnss_time_decode_bind(&mcu_reference);
      yb_mra02_context_init(&imu1_context);zed_f9p_reset_stream(F9P_A);zed_f9p_reset_stream(F9P_B);
      PhysicalWheelSpeed_InvalidateTimeline();Vehicle_CAN_State_InvalidateTime();
      WheelSpeedManager_Init();wheel_speed=(WheelSpeedData){0};
      fusion_pipeline_set_wheel_speed(&wheel_speed);
      fusion_pipeline_invalidate_timing();
      evaluation_reference=(telemetry_v3_clock_snapshot_t){0};Hello_Report();
      pps_pa15_event_t old;pps_pa15_event_snapshot(&old);
      serviced_pps_seen=1;serviced_pps_sequence=old.sequence;serviced_overcapture=old.overcapture;
    }
  }
  previous_counter_us=current;previous_counter_ms=now;counter_observed=1;
  pps_pa15_event_t event;pps_pa15_event_snapshot(&event);
  if(event.event_valid && (!serviced_pps_seen || event.sequence!=serviced_pps_sequence)) {
    uint8_t over=event.overcapture!=serviced_overcapture;
    (void)mcu_time_ref_pps(&mcu_reference,event.capture_tick_us,event.sequence,over);
    serviced_pps_sequence=event.sequence;serviced_overcapture=event.overcapture;serviced_pps_seen=1;
  }
  mcu_time_ref_expire(&mcu_reference,pps_pa15_clock_us());
}
static int Gnss_Tx_Abort(uint8_t source,void *unused)
{
  (void)unused;
  return HAL_UART_AbortTransmit_IT(source?&huart3:&huart2)==HAL_OK;
}
static int Gnss_Relay_Send(uint8_t source,const uint8_t *bytes,size_t length,void *unused)
{
  (void)unused;
  if(source>1 || !bytes || !length || length>GNSS_RELAY_FRAME_BYTES)return 0;
  return HAL_UART_Transmit_IT(source?&huart3:&huart2,(uint8_t *)(void *)bytes,(uint16_t)length)==HAL_OK;
}
static int Gnss_Config_Send(const uint8_t *bytes,size_t length,void *unused)
{
  (void)unused;
  return gnss_relay_send_config(&gnss_correction_relay,bytes,length);
}
static void Gnss_Support_Service(uint64_t now)
{
  mcu_time_ref_support_t proof;
  (void)gnss_time_decode_support(F9P_A,now,&proof);
  gnss_time_config_phase_t phase=gnss_time_config_phase_evidence(&gnss_time_configuration,now);
  proof.counter_epoch=mcu_reference.counter_epoch;proof.config_epoch=phase.configuration_epoch;
  proof.qualified=proof.qualified && phase.valid && phase.source_epoch==proof.source_epoch;
  if(phase.valid_until_us<proof.expires_tick_us)proof.expires_tick_us=phase.valid_until_us;
  mcu_time_ref_support(&mcu_reference,now,&proof);
}
static void Gnss_Time_Observer(f9p_id_t id,uint8_t cls,uint8_t msg,const uint8_t *bytes,
  uint16_t length,uint64_t received,uint8_t valid,uint32_t epoch)
{
  /* Both observers share the existing sole UBX parser. A reset/error revokes
   * configuration evidence before a later label could consume stale proof. */
  gnss_time_config_observe(&gnss_time_configuration,(uint8_t)id,cls,msg,bytes,length,received,valid,epoch);
  gnss_relay_observe(&gnss_correction_relay,(uint8_t)id,cls,msg,bytes,length,received,valid,epoch);
  gnss_time_decode_observe(id,cls,msg,bytes,length,received,valid,epoch);
  Gnss_Support_Service(received);
}
static void Evaluation_Clock(fusion_timing_snapshot_t *t)
{
  uint64_t tick=pps_pa15_clock_us();
  t->evaluation_tick_us=tick;t->evaluation_time_valid=pps_pa15_clock_ready();
  t->counter_epoch=mcu_reference.counter_epoch;t->reference_epoch=mcu_reference.reference_epoch;
  t->mapping_epoch=mcu_reference.mapping_epoch;t->map_sequence=mcu_reference.map_sequence;
  t->tai_valid=mcu_time_ref_evaluate(&mcu_reference,tick,&t->tai_ns);
  t->utc_valid=t->tai_valid && mcu_reference.utc_valid;
  telemetry_v3_clock_capture(&evaluation_reference,&mcu_reference,tick);
}
static int Gnss_Measurement_Clock(unsigned source,uint32_t tow,uint64_t now,uint64_t *tick)
{
  int64_t tai;
  if(source>1U || !gnss_time_decode_measurement((f9p_id_t)source,tow,now,&tai))return 0;
  if(!mcu_reference.tai_valid)return 0;
  if(!mcu_time_ref_inverse(&mcu_reference,tai,tick) || *tick>now)return -1;
  const gnss_time_decode_t *time=gnss_time_decode_latest((f9p_id_t)source);
  if(!time || *tick>time->gps_received_us)return -1;
  return 1;
}
#define TIMED_INPUT(prefix,input) do { \
  v.prefix##_source_id=(input).source_id;v.prefix##_source_epoch=(input).source_epoch; \
  v.prefix##_source_sequence=(input).source_sequence;v.prefix##_event=(input).event; \
  v.prefix##_event_tick_us=(input).event_tick_us;v.prefix##_receive_tick_us=(input).receive_tick_us; \
  v.prefix##_interval_start_tick_us=(input).interval_start_tick_us;v.prefix##_interval_end_tick_us=(input).interval_end_tick_us; \
  v.prefix##_event_time_valid=(input).event_time_valid;v.prefix##_physical_event_verified=(input).physical_event_verified; \
  v.prefix##_uncertainty_known=(input).uncertainty_known;v.prefix##_uncertainty_ns=(input).uncertainty_ns; \
} while(0)
/* Keep the typed/canonical encoding temporaries off the later TX/COBS stack
 * chain. Ordinary main-loop code only; no shared scratch or IRQ encoding. */
static __attribute__((noinline)) size_t Timed_State_Encode(uint8_t *payload,size_t capacity)
{
  const fusion_timing_snapshot_t *t=&pending_timed_pose.timing;
  wire_payload_timed_state_t v={.localization_sequence=pending_loc_sequence,.heading_sequence=pending_head_sequence,
    .pose_sequence=t->pose_sequence,.evaluation_tick_us=t->evaluation_tick_us,.counter_epoch=t->counter_epoch,
    .origin_epoch=t->origin_epoch,.origin_valid=t->origin_valid,.origin_lat=t->origin_lat,.origin_lon=t->origin_lon,
    .continuous=t->continuous,.heading_reliable=t->heading_reliable,.estimate_flags=pending_timed_pose.estimate_flags,
    .map_sequence=t->map_sequence,.reference_epoch=t->reference_epoch,.mapping_epoch=t->mapping_epoch,
    .tai_valid=t->tai_valid,.tai_ns=t->tai_ns,.utc_valid=t->utc_valid,.input_time_qualified=t->input_time_qualified,
    .input_uncertainty_known=t->input_uncertainty_known,.input_uncertainty_ns=t->input_uncertainty_ns};
  TIMED_INPUT(imu_raw,t->imu_raw);TIMED_INPUT(imu_euler,t->imu_euler);TIMED_INPUT(wheel,t->wheel);TIMED_INPUT(gnss_aid,t->gnss_aid);
  return wire_schema_encode_timed_state(payload,capacity,&v);
}

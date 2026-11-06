/* USART1 canonical contract (workspace root):
 * yinxicar-tree-support-main/protocol/h743/v3/h743.proto.
 * Generated typed payload/codec: App/protocol/wire_schema_generated.h, wire_pb_codec.c. */
#include "main.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "fusion_output_config.h"
#include "runtime_budget.h"
#include "runtime_tx_generation.h"
#include "pps_pa15.h"
#include "telemetry_v3.h"
#include "wire_session.h"
#include "app_boot_enter.h"
#include "boot_maintenance_rx.h"
#include "../../Bootloader/boot_request.h"
#include "boot_nonce.h"
#include "mcu_time_ref.h"
#include "gnss_time_decode.h"
#include "gnss_time_config.h"
#include "gnss_correction_relay.h"
#include "gnss_relay_wire.h"
#include "gnss_tx_guard.h"
#include "gnss_b_rover_init.h"
#include "gnss_b_uart_baud.h"
#include "gnss_b_diagnostics.h"
#include "uart_rx_recovery.h"
#include "physical_wheel_speed.h"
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

UART_HandleTypeDef huart1,huart2,huart3,huart6; DMA_HandleTypeDef hdma_usart1_rx,hdma_usart2_rx,hdma_usart3_rx,hdma_usart6_rx;
volatile uint32_t hardfault_pc,hardfault_lr;
volatile uint32_t usart6_total_rx; volatile uint16_t usart6_dma_pos;
static uint32_t wheel_skipped, report_skipped;
static uint32_t rx_budget_hits, rx_overruns, loop_max_cycles, dwt_invalid;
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
volatile uint32_t g_boot_fault_code=0U; volatile uint32_t g_boot_hal_status=0U; volatile uint32_t g_boot_dma_error=0U; TIM_HandleTypeDef htim3; IWDG_HandleTypeDef hiwdg1;
typedef struct{volatile uint32_t total,last_ms,period_ms,raw_fall,raw_rise,reject_width,reject_debounce,duplicate_irq;uint32_t previous_total;uint8_t stable_high,last_level,high_samples,low_samples;}wheel_counter_t;
static wheel_counter_t wheel_left,wheel_right; static uint8_t imu_dma[256],f9p_a_dma[1024],f9p_b_dma[1024]; 
static runtime_tx_queue_t tx_queue;
static runtime_probe_pending_t tx_probe;
static volatile uint8_t tx_busy, tx_done, tx_error;
static uint32_t tx_started_ms;
static wire_session_t wire_session;
static app_boot_enter_t boot_enter;
/* Maintenance-only DWT guard; never a measurement clock or a second reader. */
boot_maintenance_rx_t boot_maintenance_rx;
static uint8_t boot_maintenance_fallback;
static void Probe_BootMaintenance_Consume(void);
static int Boot_Enter_Send(const wire_v3_header_t *,const uint8_t *,size_t,void *);
static void Boot_Enter_Tx_Completed(const runtime_tx_slot_t *,uint8_t,uint32_t);
static mcu_time_ref_t mcu_reference;
static gnss_time_config_t gnss_time_configuration;
static gnss_correction_relay_t gnss_correction_relay;
static gnss_relay_wire_t gnss_relay_wire;
static int Relay_Wire_Send(uint8_t,const uint8_t *,size_t,uint32_t,uint8_t,void *);
static uint8_t inflight_probe_valid;
static uint32_t inflight_probe_id;
static uint64_t inflight_probe_m2;
static gnss_tx_guard_t gnss_tx_guard;
/* Read-only maintenance diagnostics; initialization is never a wire command. */
gnss_b_rover_init_t gnss_b_rover_initialization;
gnss_b_uart_baud_t gnss_b_uart_baud;
static int Gnss_B_Rebaud(uint32_t,void *);
static void Gnss_B_PollReceiveAbort(void);
static int Gnss_Tx_Abort(uint8_t,void *);
static void Gnss_Time_Observer(f9p_id_t,uint8_t,uint8_t,const uint8_t *,uint16_t,uint64_t,uint8_t,uint32_t);
static int Gnss_Config_Send(const uint8_t *,size_t,void *);
static void Gnss_Support_Service(uint64_t);
static int Gnss_Relay_Send(uint8_t,const uint8_t *,size_t,void *);
static uint32_t serviced_pps_sequence,serviced_overcapture;
static uint8_t serviced_pps_seen;
static uint8_t suppress_inflight_completion;
static uint8_t counter_observed;
static uint64_t previous_counter_us;
static uint32_t previous_counter_ms;
static void Time_Core_Service(uint32_t now);
static uint8_t uart1_rx_dma[RUNTIME_UART_RX_DMA_BYTES],uart1_rx_seen,uart1_rx_resync;
_Static_assert(RUNTIME_UART_RX_DMA_BYTES<=UINT16_MAX,"HAL DMA length must fit uint16");
static volatile uint8_t uart1_rx_ready;
static volatile uint32_t uart1_rx_turns;
static volatile uint8_t uart1_rx_error,uart1_rx_aborting;
static uint32_t uart1_rx_consumed,uart1_rx_retry_ms;
static uint64_t uart1_rx_poll_us;
static wire_v3_stream_t probe_stream;
static void Probe_Consume(uint32_t now);
static void Hello_Report(void);
static void Gnss_Config_Audit_Report(uint32_t);
#define REPORT_WIRE_BOUND(kind) (WIRE_PAYLOAD_##kind##_BYTES+WIRE_V3_HEADER_BYTES+WIRE_V3_CRC_BYTES+8U)
static int Report_Ready(size_t bytes)
{ return runtime_tx_report_ready(&tx_queue,bytes,HAL_GetTick()); }
static int Wire_Send(uint8_t kind,const uint8_t *payload,size_t length,wire_v3_header_t header,int urgent);
/* Each typed generation consumes its per-kind sequence before validation. */
#define WIRE_REPORT(kind,name,value) do { \
  wire_v3_header_t h=wire_session_header(&wire_session,WIRE_KIND_##kind,pps_pa15_clock_us()); \
  uint8_t bytes[WIRE_PAYLOAD_##kind##_BYTES]; \
  size_t length=wire_schema_encode_##name(bytes,sizeof(bytes),&(value)); \
  Wire_Send(WIRE_KIND_##kind,bytes,length,h,0); \
} while(0)

static volatile uint32_t usart1_tx_error;

static void Gnss_Pvt_Report(uint32_t);static void Raw_Imu_Report(uint32_t);static void Raw_Wheel_Report(uint32_t);static void Clock_Ref_Report(void);static void SystemClock_Config(void);static void GPIO_Init(void);static void DMA_Init(void);static void UART_Init(UART_HandleTypeDef*,USART_TypeDef*,uint32_t);static void IWDG_Init(void);static void IMU_Consume(uint32_t);static void F9P_Consume(f9p_id_t,uint32_t);static void F9P_Diag_Report(uint32_t);static void RTK_Diag_Report(uint32_t);static void Wheel_Sample_1ms(uint32_t);

/* Queue ownership stays in main; ISR never copies payloads or starts a retry. */
static __attribute__((noinline)) void USART1_TxService(uint32_t now)
{
  if (tx_busy && (tx_done || tx_error)) {
    if (tx_error) (void)HAL_UART_AbortTransmit_IT(&huart1);
    Boot_Enter_Tx_Completed(&tx_queue.slots[tx_queue.tail],!tx_error && !suppress_inflight_completion,now);
    if(!suppress_inflight_completion && !tx_error) {
      uint8_t kind=tx_queue.slots[tx_queue.tail].kind;
      uint8_t prefix=tx_queue.slots[tx_queue.tail].prefix_kind;
      if(prefix)wire_session_tx_completed(&wire_session,prefix);
      wire_session_tx_completed(&wire_session,kind);
      if(kind==WIRE_KIND_PROBE_REPLY && inflight_probe_valid)
        wire_session_probe_delivered(&wire_session,inflight_probe_id,inflight_probe_m2);
    }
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
  if (!tx_busy) {
    const runtime_tx_slot_t *slot = runtime_tx_front(&tx_queue, now);
    if (slot) {
      inflight_probe_valid=0;
      runtime_tx_slot_t *mutable=(runtime_tx_slot_t *)(void *)slot;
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





static void UART_Recover(void);
static void Runtime_Report(uint32_t now)
{
  wire_payload_runtime_diag_t v={.ts=now,.protocol=2,.build=FUSION_BUILD_ID,
    .tx_ok=tx_queue.completed,.tx_full=tx_queue.full_drops,.tx_stale=tx_queue.stale_drops,
    .tx_rate=tx_queue.rate_drops,.tx_invalid=tx_queue.invalid_drops,.tx_error=tx_queue.errors,
    .tx_age_max=tx_queue.max_start_age_ms,.fusion_skip=0,.wheel_skip=wheel_skipped,
    .loc_skip=0,.report_skip=report_skipped,.rx_budget=rx_budget_hits,
    .rx_overrun=rx_overruns,.loop_us_max=loop_max_cycles/(SystemCoreClock/1000000U),
    .fusion_us_max=0,.dwt_invalid=dwt_invalid,
    .debug_build=0}; /* Collector has no navigation fault-injection execution path. */
  WIRE_REPORT(RUNTIME_DIAG,runtime_diag,v);
}
static void Time_Report(void)
{
  pps_time_snapshot_t p;wire_payload_time_diag_t v;
  pps_pa15_snapshot(&p);telemetry_v3_time(&v,&p);
  WIRE_REPORT(TIME_DIAG,time_diag,v);
}
int main(void)
{
  HAL_Init(); SystemClock_Config();
  /* Bounded hardware entropy startup precedes DMA/interrupt-driven sensors;
   * it cannot consume their RX buffers or postpone an active acquisition cycle. */
  uint8_t nonce[16];uint8_t nonce_valid=boot_nonce_generate(nonce);
  GPIO_Init(); DMA_Init();
  uart_rx_cache_ccr=SCB->CCR; /* D-cache is not enabled by this application. */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT=0U; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  pps_pa15_init();
  if(pps_pa15_clock_ready()) {
    PhysicalWheelSpeed_SetClock(pps_pa15_clock_us);
  }
  if (PhysicalWheelSpeed_Init() != HAL_OK) Error_Handler();
  UART_Init(&huart1, USART1, RUNTIME_UART_BAUD);
  runtime_tx_init(&tx_queue, HAL_GetTick());
  UART_Init(&huart2, USART2, 115200U);
  UART_Init(&huart3, USART3, 115200U);
  UART_Init(&huart6, USART6, IMU_BAUD_RATE);
  IWDG_Init();
  yb_mra02_init(); /* Collector firmware never initializes or runs navigation fusion. */
  __HAL_UART_CLEAR_FLAG(&huart6, UART_CLEAR_OREF|UART_CLEAR_NEF|UART_CLEAR_PEF|UART_CLEAR_FEF);
  rx_seen[0]=1;rx_poll_ms[0]=HAL_GetTick();
  if (HAL_UART_Receive_DMA(&huart6, imu_dma, sizeof(imu_dma)) != HAL_OK) Error_Handler();
  zed_f9p_init();
  mcu_time_ref_init(&mcu_reference,1);gnss_time_decode_init();gnss_time_decode_bind(&mcu_reference);
  gnss_relay_init(&gnss_correction_relay,Gnss_Relay_Send,0,pps_pa15_clock_us());
  /* RTCM observation remains disabled on normal startup. */
  gnss_time_config_init(&gnss_time_configuration,Gnss_Config_Send,0,pps_pa15_clock_us());
  gnss_tx_guard_init(&gnss_tx_guard,&gnss_correction_relay,&gnss_time_configuration,Gnss_Tx_Abort,0);
  gnss_b_rover_init(&gnss_b_rover_initialization,Gnss_Relay_Send,Gnss_B_Rebaud,Gnss_Tx_Abort,0,pps_pa15_clock_us());
  zed_f9p_set_observer(Gnss_Time_Observer);
  if(pps_pa15_clock_ready()){zed_f9p_set_clock(pps_pa15_clock_us);yb_mra02_set_clock(pps_pa15_clock_us);}
  rx_seen[1]=1;rx_poll_ms[1]=HAL_GetTick();
  if (HAL_UART_Receive_DMA(&huart2, f9p_a_dma, sizeof(f9p_a_dma)) != HAL_OK) Error_Handler();
  rx_seen[2]=1;rx_poll_ms[2]=HAL_GetTick();
  if (HAL_UART_Receive_DMA(&huart3, f9p_b_dma, sizeof(f9p_b_dma)) != HAL_OK) Error_Handler();
  wire_session_init(&wire_session,nonce,nonce_valid);
  app_boot_enter_init(&boot_enter);
  gnss_relay_wire_init(&gnss_relay_wire,&gnss_correction_relay,&wire_session,Relay_Wire_Send,0,HAL_GetTick());
  wire_v3_stream_init(&probe_stream);
  uint64_t probe_arm_us=pps_pa15_clock_us();
  uart1_rx_ready=huart1.hdmarx && HAL_UART_Receive_DMA(&huart1,uart1_rx_dma,sizeof(uart1_rx_dma))==HAL_OK;
  uart1_rx_seen=uart1_rx_ready && pps_pa15_clock_ready();uart1_rx_poll_us=probe_arm_us;
  Hello_Report();
  uint32_t start = HAL_GetTick();
  uint32_t next_wheel=start+10U, next_raw_imu=start+12U, next_clock_ref=start+25U;
  uint32_t next_gnss_pvt=start+35U;
  uint32_t next_raw_wheel=start+15U, next_f9p=start+225U, next_rtk=start+325U;
  uint32_t next_time=start+725U, next_audit=start+525U;
  uint32_t next_dual=start+425U, next_runtime=start+625U, next_alive=start+825U;
  for (;;) {
    uint32_t loop_tick=HAL_GetTick();
    uint32_t loop_began=DWT->CYCCNT;
    UART_Recover();
    uint32_t now = HAL_GetTick();
    USART1_TxService(now);
    app_boot_enter_service(&boot_enter,now,Boot_Enter_Send,0);
    if(app_boot_enter_take_reset(&boot_enter))boot_request_reset();
    Time_Core_Service(now);
    Probe_Consume(now);
    IMU_Consume(now); F9P_Consume(F9P_A, now); F9P_Consume(F9P_B, now);
    if(pps_pa15_clock_ready()) {
      uint64_t configuration_now=pps_pa15_clock_us();
      gnss_b_rover_service(&gnss_b_rover_initialization,configuration_now);
      uint8_t a_available=gnss_b_normal_source_available(0,&gnss_b_rover_initialization,&gnss_b_uart_baud);
      uint8_t b_available=gnss_b_normal_source_available(1,&gnss_b_rover_initialization,&gnss_b_uart_baud);
      if(a_available) {
        if(gnss_relay_config_can_service(&gnss_correction_relay))
          gnss_time_config_service(&gnss_time_configuration,configuration_now);
        uint8_t config_busy=gnss_time_configuration.awaiting || gnss_time_configuration.pending_action ||
          gnss_time_configuration.tx_active ||
          (gnss_time_configuration.status.state==GNSS_CONFIG_READY &&
            configuration_now>=gnss_time_configuration.next_action_us);
        if(b_available)gnss_relay_service(&gnss_correction_relay,configuration_now,config_busy);
        gnss_tx_guard_service(&gnss_tx_guard,configuration_now);
      }
      Gnss_Support_Service(configuration_now);
      gnss_relay_wire_service(&gnss_relay_wire,configuration_now,HAL_GetTick());
    }
    UART_Recover(); /* An error interrupt during parsing must invalidate that parse. */
    now = HAL_GetTick();
    yb_mra02_poll(now); zed_f9p_poll(now);
    if (runtime_due(now, &next_wheel, 10U, &wheel_skipped)) {
      PhysicalWheelSpeed_Update(now);
    }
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
    DUE_REPORT(next_raw_imu,10U,RAW_IMU,Raw_Imu_Report(now));
    DUE_REPORT(next_raw_wheel,50U,RAW_WHEEL,Raw_Wheel_Report(now));
    DUE_REPORT(next_clock_ref,50U,CLOCK_REF,Clock_Ref_Report());
    DUE_REPORT(next_gnss_pvt,100U,GNSS_PVT,Gnss_Pvt_Report(now));
    DUE_REPORT(next_f9p,1000U,F9P_DIAG,F9P_Diag_Report(now));
    DUE_REPORT(next_rtk,1000U,RTK_DIAG,RTK_Diag_Report(now));
    DUE_REPORT(next_dual,1000U,DUAL_GNSS,Dual_Gnss_Report(now));
    DUE_REPORT(next_audit,1000U,GNSS_CONFIG_AUDIT,Gnss_Config_Audit_Report(now));
    DUE_REPORT(next_runtime,1000U,RUNTIME_DIAG,Runtime_Report(now));
    DUE_REPORT(next_time,1000U,TIME_DIAG,Time_Report());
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

static void Raw_Imu_Report(uint32_t now)
{
  wire_payload_raw_imu_t v;
  telemetry_v3_raw_imu(&v,yb_mra02_latest(),mcu_reference.counter_epoch,now);
  WIRE_REPORT(RAW_IMU,raw_imu,v);
}
static void Raw_Wheel_Report(uint32_t now)
{
  PhysicalWheelSpeed s;PhysicalWheelSpeed_GetObservation(&s);
  wire_payload_raw_wheel_t v;
  telemetry_v3_raw_wheel(&v,&s,mcu_reference.counter_epoch,now);
  WIRE_REPORT(RAW_WHEEL,raw_wheel,v);
}
static void Clock_Ref_Report(void)
{
  wire_payload_clock_ref_t v;telemetry_v3_clock_ref(&v,&mcu_reference);
  WIRE_REPORT(CLOCK_REF,clock_ref,v);
}

static void Gnss_Pvt_Report(uint32_t now)
{
  static uint8_t receiver_index;
  f9p_id_t id=receiver_index?F9P_B:F9P_A;
  wire_payload_gnss_pvt_t v;
  telemetry_v3_gnss_pvt(&v,zed_f9p_latest(id),zed_f9p_stats(id),
    receiver_index?11U:10U,mcu_reference.counter_epoch,now);
  WIRE_REPORT(GNSS_PVT,gnss_pvt,v);
  receiver_index^=1U;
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
}
static void F9P_Consume(f9p_id_t id, uint32_t now)
{
  if(id==F9P_B && gnss_b_uart_baud_blocked(&gnss_b_uart_baud))return;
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
    .A_HACC=a->nav_pvt_frames && (uint32_t)(now-a->last_pvt_ms)<=ZED_F9P_DATA_MAX_AGE_MS?a->h_acc_mm*0.001F:NAN,
    .B_HACC=b->nav_pvt_frames && (uint32_t)(now-b->last_pvt_ms)<=ZED_F9P_DATA_MAX_AGE_MS?b->h_acc_mm*0.001F:NAN,
    .A_SV=a->num_sv,.B_SV=b->num_sv};
  WIRE_REPORT(F9P_DIAG,f9p_diag,v);
}


static void Wheel_Update(wheel_counter_t*w,uint8_t level,uint32_t now){if(level!=w->last_level){if(level!=0U)w->raw_rise++;else w->raw_fall++;w->last_level=level;}if(level!=0U){w->low_samples=0U;if(w->stable_high!=0U)return;if(w->high_samples<WHEEL_STABLE_SAMPLES)w->high_samples++;if(w->high_samples<WHEEL_STABLE_SAMPLES)return;w->stable_high=1U;if(w->total!=0U&&(uint32_t)(now-w->last_ms)<WHEEL_DEBOUNCE_MS){w->reject_debounce++;return;}if(w->total!=0U)w->period_ms=now-w->last_ms;w->last_ms=now;w->total++;return;}if(w->stable_high==0U){if(w->high_samples!=0U){w->reject_width++;w->high_samples=0U;}return;}if(w->low_samples<WHEEL_STABLE_SAMPLES)w->low_samples++;if(w->low_samples>=WHEEL_STABLE_SAMPLES){w->stable_high=0U;w->high_samples=0U;w->low_samples=0U;}}
static void __attribute__((unused)) Wheel_Sample_1ms(uint32_t now){Wheel_Update(&wheel_left,(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET)?1U:0U,now);Wheel_Update(&wheel_right,(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_1)==GPIO_PIN_SET)?1U:0U,now);}
uint32_t wheel_left_pulses(void){return wheel_left.total;} uint32_t wheel_right_pulses(void){return wheel_right.total;} uint32_t wheel_left_rate(void){return wheel_left.period_ms?1000U/wheel_left.period_ms:0U;} uint32_t wheel_right_rate(void){return wheel_right.period_ms?1000U/wheel_right.period_ms:0U;}

static void SystemClock_Config(void){RCC_OscInitTypeDef o={0};RCC_ClkInitTypeDef c={0};HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)){}o.OscillatorType=RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;o.HSEState=RCC_HSE_ON;o.LSEState=RCC_LSE_ON;o.PLL.PLLState=RCC_PLL_ON;o.PLL.PLLSource=RCC_PLLSOURCE_HSE;o.PLL.PLLM=5;o.PLL.PLLN=160;o.PLL.PLLP=2;o.PLL.PLLQ=4;o.PLL.PLLR=2;o.PLL.PLLRGE=RCC_PLL1VCIRANGE_2;o.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;o.PLL.PLLFRACN=0;if(HAL_RCC_OscConfig(&o)!=HAL_OK)Error_Handler();c.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_D1PCLK1|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1;c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;c.SYSCLKDivider=RCC_SYSCLK_DIV1;c.AHBCLKDivider=RCC_HCLK_DIV2;c.APB3CLKDivider=RCC_APB3_DIV2;c.APB1CLKDivider=RCC_APB1_DIV2;c.APB2CLKDivider=RCC_APB2_DIV2;c.APB4CLKDivider=RCC_APB4_DIV2;if(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_4)!=HAL_OK)Error_Handler();RCC_PeriphCLKInitTypeDef pclk={0};pclk.PeriphClockSelection=RCC_PERIPHCLK_ADC;pclk.PLL2.PLL2M=5U;pclk.PLL2.PLL2N=64U;pclk.PLL2.PLL2P=8U;pclk.PLL2.PLL2Q=4U;pclk.PLL2.PLL2R=2U;pclk.PLL2.PLL2RGE=RCC_PLL2VCIRANGE_2;pclk.PLL2.PLL2VCOSEL=RCC_PLL2VCOWIDE;pclk.PLL2.PLL2FRACN=0U;pclk.AdcClockSelection=RCC_ADCCLKSOURCE_PLL2;if(HAL_RCCEx_PeriphCLKConfig(&pclk)!=HAL_OK){g_boot_fault_code=0xDA08U;g_boot_hal_status=HAL_ERROR;Error_Handler();}}
static void GPIO_Init(void){GPIO_InitTypeDef g={0};__HAL_RCC_GPIOA_CLK_ENABLE();g.Pin=GPIO_PIN_2;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOA,&g);}
static void DMA_Init(void){__HAL_RCC_DMA1_CLK_ENABLE();HAL_NVIC_SetPriority(DMA1_Stream0_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);HAL_NVIC_SetPriority(DMA1_Stream1_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);HAL_NVIC_SetPriority(DMA1_Stream2_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);HAL_NVIC_SetPriority(DMA1_Stream4_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);HAL_NVIC_SetPriority(DMA1_Stream5_IRQn,6,0);HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);}
static void UART_Init(UART_HandleTypeDef*u,USART_TypeDef*i,uint32_t baud){u->Instance=i;u->Init.BaudRate=baud;u->Init.WordLength=UART_WORDLENGTH_8B;u->Init.StopBits=UART_STOPBITS_1;u->Init.Parity=UART_PARITY_NONE;u->Init.Mode=UART_MODE_TX_RX;u->Init.HwFlowCtl=UART_HWCONTROL_NONE;u->Init.OverSampling=UART_OVERSAMPLING_16;u->Init.OneBitSampling=UART_ONE_BIT_SAMPLE_DISABLE;u->Init.ClockPrescaler=UART_PRESCALER_DIV1;if(HAL_UART_Init(u)!=HAL_OK){g_boot_hal_status=HAL_ERROR;g_boot_fault_code=(i==USART2)?0xE202U:((i==USART3)?0xE303U:((i==USART6)?0xE606U:0xE101U));Error_Handler();}}
static void IWDG_Init(void){hiwdg1.Instance=IWDG1;hiwdg1.Init.Prescaler=IWDG_PRESCALER_64;hiwdg1.Init.Window=4095;hiwdg1.Init.Reload=2000;if(HAL_IWDG_Init(&hiwdg1)!=HAL_OK)Error_Handler();}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *u)
{
  if (u == &huart1 && tx_busy) tx_done = 1U;
  else if(u==&huart2 || u==&huart3) {
    if(!gnss_b_rover_tx_complete(&gnss_b_rover_initialization,u==&huart2?0:1,1))
      gnss_tx_guard_complete(&gnss_tx_guard,u==&huart2?0:1,1);
  }
}
void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *u)
{
  if(u==&huart2 || u==&huart3) {
    if(!gnss_b_rover_tx_complete(&gnss_b_rover_initialization,u==&huart2?0:1,0))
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
    if(index==2U)Gnss_B_PollReceiveAbort();
    if(index==2U && gnss_b_uart_baud_blocked(&gnss_b_uart_baud))continue;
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
  return runtime_tx_push_tagged(&tx_queue,encoded,n,HAL_GetTick(),0,kind);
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
static int Boot_Enter_Send(const wire_v3_header_t *header,const uint8_t *bytes,size_t n,void *unused)
{
  (void)unused;
  return Wire_Send(WIRE_KIND_BOOT_ENTER_ACK,bytes,n,*header,1);
}
static void Boot_Enter_Tx_Completed(const runtime_tx_slot_t *slot,uint8_t ok,uint32_t now)
{
  if(slot->kind!=WIRE_KIND_BOOT_ENTER_ACK || slot->length<2U)return;
  uint8_t raw[64];wire_v3_frame_t frame;
  if(wire_v3_decode(slot->data,slot->length-1U,raw,sizeof(raw),&frame))
    app_boot_enter_completed(&boot_enter,&frame,ok,now);
}
static void Hello_Report(void)
{
  wire_payload_hello_t v={.boot_valid=wire_session.boot_valid,.build=FUSION_BUILD_ID,
    .uart_baud=RUNTIME_UART_BAUD,.tick_hz=pps_pa15_clock_ready()?1000000U:0U,
    .capabilities=telemetry_v3_collector_capabilities(huart1.hdmarx!=0) |
      gnss_b_hello_diagnostics(0,&gnss_b_rover_initialization,&gnss_b_uart_baud),
    .clock_provenance=pps_pa15_clock_ready()?1U:0U,.init_status=0U /* No optional CAN initialization in the collector. */};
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
static uint8_t Boot_Maintenance_Dwt_Ready(void)
{
  uint32_t control=DWT->CTRL;
  return (CoreDebug->DEMCR&CoreDebug_DEMCR_TRCENA_Msk) &&
    (control&DWT_CTRL_CYCCNTENA_Msk) && !(control&DWT_CTRL_NOCYCCNT_Msk) &&
    SystemCoreClock>=1000000U && SystemCoreClock<=480000000U;
}
static void Probe_BootMaintenance_Resync(void)
{
  wire_v3_stream_init(&probe_stream);probe_stream.discarding=1;
  uart1_rx_seen=0; /* Re-entering normal TIM2 RX must establish a new anchor. */
}
static void Probe_BootMaintenance_Consume(void)
{
  if(uart1_rx_resync) {
    boot_maintenance_rx_reset(&boot_maintenance_rx);uart1_rx_resync=0;
    Probe_BootMaintenance_Resync();
  }
  uint32_t before=DWT->CYCCNT,produced;
  uint32_t hz=SystemCoreClock,previous_resyncs=boot_maintenance_rx.resyncs;
  if(!Probe_Produced(&produced)) {
    boot_maintenance_rx_reset(&boot_maintenance_rx);Probe_BootMaintenance_Resync();return;
  }
  uint32_t after=DWT->CYCCNT;
  uint16_t count=boot_maintenance_rx_batch(&boot_maintenance_rx,produced,&uart1_rx_consumed,
    before,after,HAL_GetTick(),hz,Boot_Maintenance_Dwt_Ready(),sizeof(uart1_rx_dma),64U);
  if(boot_maintenance_rx.resyncs!=previous_resyncs)Probe_BootMaintenance_Resync();
  if(!count)return;
  uint8_t scratch[64];uint32_t start=uart1_rx_consumed;
  for(unsigned i=0;i<count;i++)scratch[i]=uart1_rx_dma[(start+i)%sizeof(uart1_rx_dma)];
  if(!Probe_Produced(&produced)) {
    boot_maintenance_rx_reset(&boot_maintenance_rx);Probe_BootMaintenance_Resync();return;
  }
  if(!boot_maintenance_rx_copy_safe(&boot_maintenance_rx,produced,start,&uart1_rx_consumed,
      before,DWT->CYCCNT,HAL_GetTick(),SystemCoreClock,Boot_Maintenance_Dwt_Ready(),sizeof(uart1_rx_dma))) {
    Probe_BootMaintenance_Resync();return;
  }
  /* Only kind249 reaches its typed/CRC/full-boot-nonce gate. This route never
   * creates a TIM2 tick, probe ledger, clock reference, UTC seed or relay input. */
  (void)boot_maintenance_rx_feed(&boot_maintenance_rx,&probe_stream,&boot_enter,scratch,count,
    wire_session.boot_id,wire_session.boot_valid,HAL_GetTick());
  uart1_rx_consumed+=count;
}
static __attribute__((noinline)) void Probe_Consume(uint32_t now)
{
  if(!huart1.hdmarx)return; /* Optional probe DMA failure never stops sensor collection. */
  if(uart1_rx_aborting)return;
  if(uart1_rx_error) {
    gnss_relay_wire_reset(&gnss_relay_wire);
    wire_session.delivered.valid=wire_session.candidate.valid=0;
    boot_maintenance_rx_reset(&boot_maintenance_rx);Probe_BootMaintenance_Resync();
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
    /* Ordinary timing/relay reception remains disabled. DWT can establish a
     * private maintenance DMA budget without granting TIM2/UTC qualification. */
    if(!boot_maintenance_fallback) {
      boot_maintenance_fallback=1;boot_maintenance_rx_reset(&boot_maintenance_rx);
      Probe_BootMaintenance_Resync();
    }
    Probe_BootMaintenance_Consume();return;
  }
  if(boot_maintenance_fallback) {
    boot_maintenance_fallback=0;boot_maintenance_rx_reset(&boot_maintenance_rx);
    Probe_BootMaintenance_Resync();uart1_rx_resync=1;
  }
  uint8_t scratch[64];uint32_t count=Probe_Read(scratch,sizeof(scratch));
  for(unsigned i=0;i<count;++i) {
    wire_v3_frame_t frame;
    /* Max127B fragment crosses healthy64B polls; capacity-derived8ms
     * guard still discards DMA ambiguity. No unrestricted774B input parsing. */
    if(wire_v3_stream_feed_bounded(&probe_stream,scratch[i],126U,&frame)) {
      uint64_t m2=pps_pa15_clock_us();
      Gnss_Support_Service(m2);
      if(app_boot_enter_consume(&boot_enter,&frame,wire_session.boot_id,wire_session.boot_valid,now))continue;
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
      if(index!=2U || !gnss_b_uart_baud_blocked(&gnss_b_uart_baud))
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
      /* Retire boot-entry grants with the old MCU session before its queued
       * or late physical-TC completion can authorize a reset. */
      app_boot_enter_init(&boot_enter);
      runtime_tx_purge_pending(&tx_queue);
      runtime_probe_cancel(&tx_probe,&tx_queue);
      gnss_relay_wire_reset(&gnss_relay_wire);
      suppress_inflight_completion=tx_busy;
      (void)wire_session_rotate_counter(&wire_session,next_epoch);
      mcu_time_ref_init(&mcu_reference,next_epoch);mcu_time_ref_invalidate(&mcu_reference,MCU_TIME_REASON_TIME_JUMP);
      gnss_time_decode_init();gnss_time_decode_bind(&mcu_reference);
      yb_mra02_context_init(&imu1_context);zed_f9p_reset_stream(F9P_A);zed_f9p_reset_stream(F9P_B);
      PhysicalWheelSpeed_InvalidateTimeline();
      Hello_Report();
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
static void Gnss_B_PollReceiveAbort(void)
{
  /* Fixed USART3 RX route only. No global IRQ mask, no NVIC pending clear.
   * UART RX requests/interrupts are checked disabled inside the HAL gate;
   * the UART TX ISR remains independent and retains its own buffer. */
  DMA_HandleTypeDef *dma=huart3.hdmarx;
  if(huart3.Instance!=USART3 || dma!=&hdma_usart3_rx || dma->Parent!=&huart3 ||
      dma->Instance!=DMA1_Stream1 || dma->StreamBaseAddress!=(uintptr_t)DMA1 ||
      dma->StreamIndex!=6U || HAL_DMA_GetState(dma)!=HAL_DMA_STATE_ABORT)return;
  uint32_t enabled=NVIC_GetEnableIRQ(DMA1_Stream1_IRQn);
  NVIC_DisableIRQ(DMA1_Stream1_IRQn);__DSB();__ISB();
  if(!NVIC_GetActive(DMA1_Stream1_IRQn))
    (void)HAL_UART_PollReceiveAbort(&huart3);
  /* A previously pending IRQ may run empty after flag acknowledgement. Its
   * callback cannot repeat: HAL has already published READY and disabled IT. */
  if(enabled)NVIC_EnableIRQ(DMA1_Stream1_IRQn);
}
static int Gnss_B_Baud_Matches(uint32_t baud,void *unused)
{
  (void)unused;
  return huart3.Init.BaudRate==baud && huart3.RxState==HAL_UART_STATE_BUSY_RX &&
    (huart3.Instance->CR3&USART_CR3_DMAR) && huart3.hdmarx &&
    HAL_DMA_GetState(huart3.hdmarx)==HAL_DMA_STATE_BUSY &&
    (((DMA_Stream_TypeDef *)huart3.hdmarx->Instance)->CR&DMA_SxCR_EN) &&
    sensor_rx_abort_phase[2]==RX_ABORT_IDLE && !uart_rx_recovery_blocked(&sensor_rx_recovery[2]);
}
static int Gnss_B_Baud_Available(void *unused)
{
  (void)unused;
  return huart3.gState==HAL_UART_STATE_READY && sensor_rx_abort_phase[2]==RX_ABORT_IDLE &&
    !uart_rx_recovery_blocked(&sensor_rx_recovery[2]) && huart3.hdmarx &&
    HAL_DMA_GetState(huart3.hdmarx)!=HAL_DMA_STATE_ABORT;
}
static int Gnss_B_Baud_Abort(void *unused)
{
  (void)unused;int result=Sensor_Rx_Abort((void *)(uintptr_t)2U);
  return result==HAL_OK?1:(result==HAL_BUSY?0:-1);
}
static int Gnss_B_Baud_Quiet(void *unused)
{
  (void)unused;Sensor_Rx_AbortPoll(2U);
  return sensor_rx_abort_phase[2]==RX_ABORT_IDLE && Sensor_Rx_Ready((void *)(uintptr_t)2U);
}
static void Gnss_B_Baud_Disable(void *unused)
{(void)unused;__HAL_UART_DISABLE(&huart3);}
static int Gnss_B_Baud_Disabled(void *unused)
{(void)unused;return !(huart3.Instance->ISR&(USART_ISR_TEACK|USART_ISR_REACK));}
static uint32_t Gnss_B_KernelClock(void)
{
  /* Same clock mux and frequency calculation as this HAL's UART_SetConfig.
   * Its RCCEx_GetPeriphCLKFreq has no USART branch and returns0 for USART3. */
  uint32_t source=UART_CLOCKSOURCE_UNDEFINED;
  UART_GETCLOCKSOURCE(&huart3,source);
  switch(source) {
    case UART_CLOCKSOURCE_D2PCLK1:return HAL_RCC_GetPCLK1Freq();
    case UART_CLOCKSOURCE_D2PCLK2:return HAL_RCC_GetPCLK2Freq();
    case UART_CLOCKSOURCE_PLL2: {
      PLL2_ClocksTypeDef clocks;HAL_RCCEx_GetPLL2ClockFreq(&clocks);
      return clocks.PLL2_Q_Frequency;
    }
    case UART_CLOCKSOURCE_PLL3: {
      PLL3_ClocksTypeDef clocks;HAL_RCCEx_GetPLL3ClockFreq(&clocks);
      return clocks.PLL3_Q_Frequency;
    }
    case UART_CLOCKSOURCE_HSI:
      return __HAL_RCC_GET_FLAG(RCC_FLAG_HSIDIV)?
        (uint32_t)(HSI_VALUE>>(__HAL_RCC_GET_HSI_DIVIDER()>>3U)):(uint32_t)HSI_VALUE;
    case UART_CLOCKSOURCE_CSI:return (uint32_t)CSI_VALUE;
    case UART_CLOCKSOURCE_LSE:return (uint32_t)LSE_VALUE;
    default:return 0;
  }
}
static int Gnss_B_Baud_Enable(uint32_t baud,void *unused)
{
  (void)unused;
  if(baud!=38400U && baud!=115200U)return 0;
  uint32_t clock=Gnss_B_KernelClock();
  uint32_t divisor=clock?(clock+baud/2U)/baud:0U;
  if(huart3.Init.OverSampling!=UART_OVERSAMPLING_16 ||
      huart3.Init.ClockPrescaler!=UART_PRESCALER_DIV1 || divisor<16U || divisor>65535U)return 0;
  huart3.Instance->BRR=divisor;huart3.Init.BaudRate=baud;
  __HAL_UART_SEND_REQ(&huart3,UART_RXDATA_FLUSH_REQUEST);__HAL_UART_ENABLE(&huart3);return 1;
}
static int Gnss_B_Baud_Enabled(void *unused)
{
  (void)unused;
  return (huart3.Instance->ISR&(USART_ISR_TEACK|USART_ISR_REACK))==(USART_ISR_TEACK|USART_ISR_REACK);
}
static int Gnss_B_Baud_Start(void *unused)
{
  (void)unused;zed_f9p_reset_stream(F9P_B);
  return Sensor_Rx_Start((void *)(uintptr_t)2U)==HAL_OK;
}
static int Gnss_B_Rebaud(uint32_t baud,void *unused)
{
  (void)unused;
  const gnss_b_uart_baud_ops_t ops={Gnss_B_Baud_Matches,Gnss_B_Baud_Available,
    Gnss_B_Baud_Abort,Gnss_B_Baud_Quiet,Gnss_B_Baud_Disable,Gnss_B_Baud_Disabled,
    Gnss_B_Baud_Enable,Gnss_B_Baud_Enabled,Gnss_B_Baud_Start,0};
  return gnss_b_uart_baud_change(&gnss_b_uart_baud,baud,pps_pa15_clock_us(),&ops);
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
  if(!gnss_b_normal_source_available((uint8_t)id,&gnss_b_rover_initialization,&gnss_b_uart_baud))
    gnss_b_rover_observe(&gnss_b_rover_initialization,(uint8_t)id,cls,msg,bytes,length,received,valid,epoch);
  else {
    gnss_time_config_observe(&gnss_time_configuration,(uint8_t)id,cls,msg,bytes,length,received,valid,epoch);
    gnss_relay_observe(&gnss_correction_relay,(uint8_t)id,cls,msg,bytes,length,received,valid,epoch);
  }
  gnss_time_decode_observe(id,cls,msg,bytes,length,received,valid,epoch);
  Gnss_Support_Service(received);
}

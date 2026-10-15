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
#include "localization_text.h"
#include "fusion_debug.h"
#include "chassis_can.h"
#include "physical_wheel_speed.h"
#include "wheel_speed_manager.h"
#include "../../App/localization/localization_protocol.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static void Dual_Gnss_Report(uint32_t now);

#if FUSION_DEBUG_OUTPUT_ENABLE
#define LOCALIZATION_SCHEDULE_20HZ(now) do { static uint32_t localization_last_tick; if ((uint32_t)((now) - localization_last_tick) >= 50U) { localization_last_tick = (now); Localization_Packet_Report(); } } while (0)
#else
#define LOCALIZATION_SCHEDULE_20HZ(now) ((void)(now))
#endif
#define fusion_pipeline_step_100hz(now) do { fusion_pipeline_step_100hz(now); LOCALIZATION_SCHEDULE_20HZ(now); } while (0)

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define IMU_BAUD_RATE 115200U
#define UART_TX_QUEUE_SIZE 16U
#define WHEEL_DEBOUNCE_MS 2U
#define WHEEL_STABLE_SAMPLES 3U /* 1 kHz samples: first observation plus 2 ms stable */
#define WHEEL_TIMEOUT_MS 500U
#define REPORT_PERIOD_MS 500U
#if FUSION_DEBUG_OUTPUT_ENABLE
#define METERS_PER_PULSE 0.001245910886

static uint32_t localization_tx_count;
static uint8_t Localization_Uart_Write(const uint8_t *data, size_t length);
void Localization_Packet_Report(void);
#endif

UART_HandleTypeDef huart1,huart2,huart3,huart8,huart6; DMA_HandleTypeDef hdma_usart2_rx,hdma_usart3_rx,hdma_uart8_rx,hdma_usart6_rx;
volatile uint32_t hardfault_pc,hardfault_lr;
volatile uint32_t usart6_total_rx,uart8_total_rx,uart8_rx_bytes,imu2_frame_ok; volatile uint16_t usart6_dma_pos,uart8_dma_pos;
volatile uint16_t uart8_last_ndtr; volatile uint32_t uart8_consume_count; static uint32_t fusion_skipped, wheel_skipped, localization_skipped, report_skipped;
static uint32_t rx_budget_hits, rx_overruns, loop_max_cycles, fusion_max_cycles, dwt_invalid;
static volatile uint32_t rx_turns[3];
static uint32_t rx_consumed[3], rx_poll_ms[3];
static uint8_t rx_seen[3];
static volatile uint8_t uart_recovery_pending;
volatile uint32_t g_boot_fault_code=0U; volatile uint32_t g_boot_hal_status=0U; volatile uint32_t g_boot_dma_error=0U; FDCAN_HandleTypeDef hfdcan1,hfdcan2; TIM_HandleTypeDef htim2,htim3; IWDG_HandleTypeDef hiwdg1;
static PhysicalWheelSpeed physical_wheels; static WheelSpeedData wheel_speed;
typedef struct{volatile uint32_t total,last_ms,period_ms,raw_fall,raw_rise,reject_width,reject_debounce,duplicate_irq;uint32_t previous_total;uint8_t stable_high,last_level,high_samples,low_samples;}wheel_counter_t;
static wheel_counter_t wheel_left,wheel_right; static uint8_t imu_dma[256],f9p_a_dma[1024],f9p_b_dma[1024]; 
static runtime_tx_queue_t tx_queue;
static volatile uint8_t tx_busy, tx_done, tx_error;
static uint32_t tx_started_ms;
static volatile uint32_t usart1_tx_error;
#if FUSION_DEBUG_OUTPUT_ENABLE
static uint32_t frame_seq;
#endif

static void Wheel_Report(uint32_t);static void SystemClock_Config(void);static void GPIO_Init(void);static void DMA_Init(void);static void UART_Init(UART_HandleTypeDef*,USART_TypeDef*,uint32_t);static void IWDG_Init(void);static void IMU_Consume(uint32_t);static void F9P_Consume(f9p_id_t,uint32_t);static void F9P_Diag_Report(uint32_t);static void RTK_Diag_Report(uint32_t);static void Wheel_Sample_1ms(uint32_t);static void Localization_Final_Text_Report(void);

#if FUSION_DEBUG_OUTPUT_ENABLE
static void Report(uint32_t);static void Report_Dual_IMU(uint32_t);static void Pose_Report(uint32_t);static void Can_Debug_Report(uint32_t);static void Fusion_Pose_Text_Report(void);
#endif
/* Queue ownership stays in main; ISR never copies payloads or starts a retry. */
static void USART1_TxService(uint32_t now)
{
  if (tx_busy && (tx_done || tx_error)) {
    if (tx_error) (void)HAL_UART_AbortTransmit_IT(&huart1);
    runtime_tx_complete(&tx_queue, !tx_error);
    tx_busy = tx_done = tx_error = 0U;
  }
  if (tx_busy && (uint32_t)(now - tx_started_ms) > 200U) {
    /* IT abort only, never a polling transmit. Driver WCET is a bench item. */
    (void)HAL_UART_AbortTransmit_IT(&huart1);
    runtime_tx_complete(&tx_queue, 0);
    tx_busy = tx_done = tx_error = 0U;
    usart1_tx_error++;
  }
  if (!tx_busy) {
    const runtime_tx_slot_t *slot = runtime_tx_front(&tx_queue, now);
    if (slot) {
      tx_done = tx_error = 0U;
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
static void USART1_Transmit(const char *s, uint16_t length)
{
  (void)runtime_tx_push(&tx_queue, s, length, HAL_GetTick(), 0);
}
static void USART1_Localization(const char *s, uint16_t length)
{
  (void)runtime_tx_push(&tx_queue, s, length, HAL_GetTick(), 1);
}
#if FUSION_DEBUG_OUTPUT_ENABLE
static uint8_t Localization_Uart_Write(const uint8_t *data,size_t length){if((data==NULL)||(length>UINT16_MAX))return 0U;USART1_Transmit((const char *)data,(uint16_t)length);localization_tx_count++;return 1U;}
void Localization_Packet_Report(void){FusionPose_t pose;LocalizationPacket_t packet;if(Fusion_GetPose(&pose)!=0U){if(Localization_Pack(&pose,&packet)!=0U)(void)Localization_Send(&packet,Localization_Uart_Write);}}
#endif
static void log_line(const char*s){size_t length=strlen(s);if(length<=UINT16_MAX)USART1_Transmit(s,(uint16_t)length);else usart1_tx_error++;}
static void boot_mark(const char*s)
{
  size_t length = strlen(s);
  if ((length == 0U) || (length > UINT16_MAX)) {
    return;
  }
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)(void *)s, (uint16_t)length, 100U);
}

static void Localization_Final_Text_Report(void)
{
  FusionPose_t p;
  float hi,hd,he,hf;
  uint8_t hv,hc;
  uint32_t ha;
  const char *hs;
  char line[512],imu_s[24],dual_s[24],err_s[24],fused_s[24];
  if (!Fusion_GetPose(&p)) return;
  fusion_heading_diag(&hi,&hd,&hv,&hc,&ha,&he,&hf,&hs);
  int n=localization_text_format(line,sizeof(line),&p,hd,hv,hf);
  if(n>0)USART1_Localization(line,(uint16_t)n);
  static uint32_t next_heading;
  if(!runtime_due(p.timestamp_ms,&next_heading,500U,&report_skipped))return;
  localization_fmt_fixed(imu_s,sizeof(imu_s),hi,3);
  localization_fmt_fixed(dual_s,sizeof(dual_s),hd,3);
  localization_fmt_fixed(err_s,sizeof(err_s),he,3);
  localization_fmt_fixed(fused_s,sizeof(fused_s),p.fused_heading_valid?hf:NAN,3);
  n=snprintf(line,sizeof(line),"HEADING_FUSION,imu=%s,dual=%s,dual_valid=%u,dual_carr=%u,dual_age=%lu,error=%s,fused=%s,source=%s\r\n",
      imu_s,dual_s,(unsigned)hv,(unsigned)hc,(unsigned long)ha,err_s,fused_s,hs);
  if(n>0&&(size_t)n<sizeof(line))USART1_Transmit(line,(uint16_t)n);
}

static void UART_Recover(void);
static void Runtime_Report(uint32_t now)
{
  char line[512];
  int n = snprintf(line, sizeof(line),
      "RUNTIME_DIAG,ts=%lu,protocol=2,build=" FUSION_BUILD_ID ",tx_ok=%lu,tx_full=%lu,tx_stale=%lu,tx_rate=%lu,tx_invalid=%lu,tx_error=%lu,tx_age_max=%lu,fusion_skip=%lu,wheel_skip=%lu,loc_skip=%lu,report_skip=%lu,rx_budget=%lu,rx_overrun=%lu,loop_us_max=%lu,fusion_us_max=%lu,dwt_invalid=%lu,debug_build=%u\r\n",
      (unsigned long)now, (unsigned long)tx_queue.completed,
      (unsigned long)tx_queue.full_drops, (unsigned long)tx_queue.stale_drops,
      (unsigned long)tx_queue.rate_drops, (unsigned long)tx_queue.invalid_drops,
      (unsigned long)tx_queue.errors, (unsigned long)tx_queue.max_start_age_ms,
      (unsigned long)fusion_skipped, (unsigned long)wheel_skipped,
      (unsigned long)localization_skipped, (unsigned long)report_skipped,
      (unsigned long)rx_budget_hits, (unsigned long)rx_overruns,
      (unsigned long)(loop_max_cycles/(SystemCoreClock/1000000U)),
      (unsigned long)(fusion_max_cycles/(SystemCoreClock/1000000U)),
      (unsigned long)dwt_invalid,
      (unsigned)FUSION_FAULT_INJECTION_ENABLE);
  if (n > 0 && (size_t)n < sizeof(line)) USART1_Transmit(line, (uint16_t)n);
}
static void Navigation_Report(uint32_t now)
{
  const fusion_nav_diag_t *d=fusion_navigation_diag();
  const fusion_frame_t *f=fusion_pipeline_output();
  FusionPose_t snapshot;Fusion_GetPose(&snapshot);
  char lat[24],lon[24],dist[24],line[768];
  localization_fmt_fixed(lat,sizeof(lat),d->origin_latitude_deg,8);
  localization_fmt_fixed(lon,sizeof(lon),d->origin_longitude_deg,8);
  localization_fmt_fixed(dist,sizeof(dist),d->dr_distance_m,3);
  int n=snprintf(line,sizeof(line),
      "NAV_DIAG,ts=%lu,source=%u,dr=%u,continuous=%u,aligned=%u,alignment_source=%u,estimate_flags=%u,heading_reliable=%u,accuracy_current=%u,stationary=%u,static_hold=%u,static_degraded=%u,drift_reject=%u,origin_valid=%u,origin_lat=%s,origin_lon=%s,dr_age=%lu,aiding_age=%lu,dr_distance=%s,limit=%u,recovery=%u,gnss_reject=%lu,heading_reject=%lu,time_gap=%lu,reanchors=%lu,debug_mask=%lu,imu_age=%lu,gnss_a_age=%lu,gnss_b_age=%lu,wheel_age=%lu,gnss_hacc_limit=%.3f\r\n",
      (unsigned long)now,(unsigned)d->position_source,(unsigned)d->dr_active,
      (unsigned)d->continuous,(unsigned)d->heading_aligned,(unsigned)d->heading_alignment_source,(unsigned)snapshot.estimate_flags,(unsigned)(snapshot.heading_valid && (d->heading_alignment_source==1U||d->heading_alignment_source==2U)),(unsigned)snapshot.absolute_position_valid,(unsigned)d->stationary,(unsigned)d->static_hold,(unsigned)d->static_degraded,(unsigned)d->drift_reject_count,(unsigned)d->origin_valid,
      lat,lon,(unsigned long)d->dr_age_ms,(unsigned long)d->aiding_age_ms,dist,(unsigned)d->limit_exceeded,
      (unsigned)d->recovery_count,(unsigned long)d->rejected_gnss,
      (unsigned long)d->rejected_heading,(unsigned long)d->time_gaps,
      (unsigned long)d->reanchors,(unsigned long)fusion_debug_mask(),
      (unsigned long)(f->imu.euler_valid?now-f->imu.euler_timestamp_ms:UINT32_MAX),
      (unsigned long)(f->gnss_a.state==SENSOR_ONLINE?now-f->gnss_a.timestamp_ms:UINT32_MAX),
      (unsigned long)(f->gnss_b.state==SENSOR_ONLINE?now-f->gnss_b.timestamp_ms:UINT32_MAX),
      (unsigned long)(wheel_speed.valid?now-wheel_speed.timestamp_ms:UINT32_MAX),
      (double)FUSION_GNSS_MAX_HACC_M);
  if(n>0 && (size_t)n<sizeof(line))USART1_Transmit(line,(uint16_t)n);
}
int main(void)
{
  uint8_t can_available = 0U;
  HAL_Init(); SystemClock_Config(); GPIO_Init(); DMA_Init();
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT=0U; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  if (PhysicalWheelSpeed_Init() != HAL_OK) Error_Handler();
  WheelSpeedManager_Init();
  UART_Init(&huart1, USART1, 115200U);
  runtime_tx_init(&tx_queue, HAL_GetTick());
  boot_mark("H743_ALIVE,V=" FUSION_BUILD_ID "\r\n");
  UART_Init(&huart2, USART2, 115200U);
  UART_Init(&huart3, USART3, 115200U);
  UART_Init(&huart6, USART6, IMU_BAUD_RATE);
  IWDG_Init();
#if FUSION_IMU2_SOFT_UART_ENABLE
  imu2_soft_uart_init();
#endif
  yb_mra02_init(); fusion_debug_init(); fusion_pipeline_init();
  can_available = (chassis_can_init(&hfdcan1, &hfdcan2) == 0U);
  boot_mark(can_available ? "BOOT_CAN_OK\r\n" : "BOOT_CAN_FAIL\r\n");
  __HAL_UART_CLEAR_FLAG(&huart6, UART_CLEAR_OREF|UART_CLEAR_NEF|UART_CLEAR_PEF|UART_CLEAR_FEF);
  if (HAL_UART_Receive_DMA(&huart6, imu_dma, sizeof(imu_dma)) != HAL_OK) Error_Handler();
  zed_f9p_init();
  if (HAL_UART_Receive_DMA(&huart2, f9p_a_dma, sizeof(f9p_a_dma)) != HAL_OK) Error_Handler();
  if (HAL_UART_Receive_DMA(&huart3, f9p_b_dma, sizeof(f9p_b_dma)) != HAL_OK) Error_Handler();
  log_line("H743 IMU+WHEEL+F9P READY CH340=USART1 115200\r\n");
  uint32_t start = HAL_GetTick();
  uint32_t next_wheel=start+10U, next_fusion=start+10U, next_localization=start+50U;
  uint32_t next_wheel_report=start+125U, next_f9p=start+225U, next_rtk=start+325U;
  uint32_t next_dual=start+425U, next_runtime=start+625U, next_alive=start+825U, next_nav=start+925U;
#if FUSION_DEBUG_OUTPUT_ENABLE
  uint32_t next_debug=start+1000U;
#endif
  for (;;) {
    uint32_t loop_tick=HAL_GetTick();
    uint32_t loop_began=DWT->CYCCNT;
    UART_Recover();
    uint32_t now = HAL_GetTick();
    USART1_TxService(now);
    IMU_Consume(now); F9P_Consume(F9P_A, now); F9P_Consume(F9P_B, now);
    UART_Recover(); /* An error interrupt during parsing must invalidate that parse. */
    now = HAL_GetTick();
    yb_mra02_poll(now); zed_f9p_poll(now); fusion_debug_poll(now);
    if (can_available) chassis_can_poll(now);
    if (runtime_due(now, &next_wheel, 10U, &wheel_skipped)) {
      PhysicalWheelSpeed_Update(now); PhysicalWheelSpeed_GetLatest(now, &physical_wheels);
      const imu_sample_t *imu=yb_mra02_latest();
      const gnss_sample_t *gnss=zed_f9p_latest(F9P_A);
      if (gnss->state != SENSOR_ONLINE) gnss=zed_f9p_latest(F9P_B);
      WheelSpeedManager_SetSlipContext(gnss->ground_speed_mps, gnss->ground_speed_valid,
          imu->gyro_rps[2], imu->state==SENSOR_ONLINE && imu->raw_valid &&
          (uint32_t)(now-imu->raw_timestamp_ms)<=100U);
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
    if (runtime_due(now, &next_localization, 50U, &localization_skipped)) Localization_Final_Text_Report();
    if (runtime_due(now, &next_wheel_report, 500U, &report_skipped)) Wheel_Report(now);
    if (runtime_due(now, &next_f9p, 1000U, &report_skipped)) F9P_Diag_Report(now);
    if (runtime_due(now, &next_rtk, 1000U, &report_skipped)) RTK_Diag_Report(now);
    if (runtime_due(now, &next_dual, 1000U, &report_skipped)) Dual_Gnss_Report(now);
    if (runtime_due(now, &next_runtime, 1000U, &report_skipped)) Runtime_Report(now);
    if (runtime_due(now, &next_nav, 1000U, &report_skipped)) Navigation_Report(now);
    if (runtime_due(now, &next_alive, 1000U, &report_skipped)) USART1_Transmit("BOOT_ALIVE\r\n",12U);
#if FUSION_DEBUG_OUTPUT_ENABLE
    if (runtime_due(now, &next_debug, 1000U, &report_skipped)) {
      Fusion_Pose_Text_Report(); Report(now); Pose_Report(now); Can_Debug_Report(now);
    }
#endif
    USART1_TxService(HAL_GetTick());
    (void)HAL_IWDG_Refresh(&hiwdg1);
    uint32_t loop_cycles=DWT->CYCCNT-loop_began;
    if(runtime_cycle_sample_valid(loop_cycles,HAL_GetTick()-loop_tick,SystemCoreClock)) {
      if(loop_cycles>loop_max_cycles)loop_max_cycles=loop_cycles;
    } else dwt_invalid++;
  }
}

static void Wheel_Report(uint32_t now){char x[512];int n=WheelSpeedManager_DebugLine(now,x,sizeof(x));if(n>0&&(size_t)n<sizeof(x))USART1_Transmit(x,(uint16_t)n);}
#if FUSION_DEBUG_OUTPUT_ENABLE
static void Fusion_Pose_Text_Report(void){FusionPose_t p;char x[600];int n;if(Fusion_GetPose(&p)==0U)return;n=snprintf(x,sizeof(x),"FUSION_POSE,ts=%lu,lat=%.8f,lon=%.8f,alt=%.3f,local_x=%.3f,local_y=%.3f,roll=%.6f,pitch=%.6f,yaw=%.6f,vx=%.3f,vy=%.3f,gnss_a=%u,gnss_b=%u,imu=%u,fix=%u,acc=%.3f,mode=%s,position_valid=%u,speed_valid=%u,velocity_vector_valid=%u,velocity_valid=%u,attitude_valid=%u,wheel_valid=%u,absolute_position_valid=%u,wheel_distance=%.3f\r\n",(unsigned long)p.timestamp_ms,p.latitude,p.longitude,(double)p.altitude,(double)p.local_x_m,(double)p.local_y_m,(double)p.roll,(double)p.pitch,(double)p.yaw,(double)p.velocity_x,(double)p.velocity_y,(unsigned)p.gnss_a_valid,(unsigned)p.gnss_b_valid,(unsigned)p.imu_valid,(unsigned)p.fix_type,(double)p.position_accuracy,Fusion_Mode_Name(p.mode),(unsigned)p.position_valid,(unsigned)p.speed_valid,(unsigned)p.velocity_vector_valid,(unsigned)p.velocity_valid,(unsigned)p.attitude_valid,(unsigned)p.wheel_valid,(unsigned)p.absolute_position_valid,(double)p.wheel_distance_m);if(n>0&&(size_t)n<sizeof(x))USART1_Transmit(x,(uint16_t)n);}

static void Can_Debug_Report(uint32_t now){char x[256];int n=chassis_can_debug_line(now,x,sizeof(x));if(n>0&&(size_t)n<sizeof(x))USART1_Transmit(x,(uint16_t)n);}


static void Pose_Report(uint32_t now){FusionPose_t p;const zed_f9p_stats_t*a=zed_f9p_stats(F9P_A),*b=zed_f9p_stats(F9P_B);if(Fusion_GetPose(&p)==0U)return;char x[384];if((p.gnss_a_valid==0U)&&(p.gnss_b_valid==0U)&&(p.imu_valid==0U)){int n=snprintf(x,sizeof(x),"POSE_INVALID timestamp=%lu F9P_A_RX=%lu F9P_B_RX=%lu IMU_RX=%lu\r\n",(unsigned long)now,(unsigned long)a->rx_bytes,(unsigned long)b->rx_bytes,(unsigned long)usart6_total_rx);if(n>0&&(size_t)n<sizeof(x))USART1_Transmit(x,(uint16_t)n);return;}int n=snprintf(x,sizeof(x),"POSE:\r\nlat=%.8f\r\nlon=%.8f\r\nalt=%.3f\r\nroll=%.6f\r\npitch=%.6f\r\nyaw=%.6f\r\nvx=%.3f\r\nvy=%.3f\r\ngnss_a=%u\r\ngnss_b=%u\r\nimu=%u\r\nfix=%u\r\ntimestamp=%lu\r\nF9P_A_RX=%lu\r\nF9P_B_RX=%lu\r\nIMU_RX=%lu\r\n",p.latitude,p.longitude,(double)p.altitude,(double)p.roll,(double)p.pitch,(double)p.yaw,(double)p.velocity_x,(double)p.velocity_y,(unsigned)p.gnss_a_valid,(unsigned)p.gnss_b_valid,(unsigned)p.imu_valid,(unsigned)p.fix_type,(unsigned long)p.timestamp_ms,(unsigned long)a->rx_bytes,(unsigned long)b->rx_bytes,(unsigned long)usart6_total_rx);if(n>0&&(size_t)n<sizeof(x))USART1_Transmit(x,(uint16_t)n);}
#endif

static uint32_t UART_Produced(unsigned index, UART_HandleTypeDef *u, uint16_t size, uint32_t now)
{
  uint32_t produced=rx_consumed[index];
  uint8_t stable=0U;
  uint32_t key=__get_PRIMASK(); __disable_irq();
  for (unsigned attempt=0U; attempt<3U; ++attempt) {
    uint32_t turns=rx_turns[index];
    uint32_t tc_before=__HAL_DMA_GET_FLAG(u->hdmarx,__HAL_DMA_GET_TC_FLAG_INDEX(u->hdmarx));
    uint32_t remaining=__HAL_DMA_GET_COUNTER(u->hdmarx);
    uint32_t tc_after=__HAL_DMA_GET_FLAG(u->hdmarx,__HAL_DMA_GET_TC_FLAG_INDEX(u->hdmarx));
    if (tc_before!=tc_after) continue;
    produced=runtime_dma_total(turns,remaining,size,tc_after!=0U);
    stable=1U; break;
  }
  if (!key) __enable_irq();
  if (!stable) { rx_budget_hits++; return rx_consumed[index]; }
  uint32_t count=produced-rx_consumed[index];
  /* Exact wrap counters plus a wall-time guard: a long IRQ/main stall may hide
   * multiple hardware wraps. Discard ambiguity instead of parsing stale bytes. */
  uint32_t max_poll_gap_ms=(uint32_t)size*10000U/115200U;
  if (count>=size || (rx_seen[index] && (uint32_t)(now-rx_poll_ms[index])>=max_poll_gap_ms)) {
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
  if (u==&huart6) rx_turns[0]++;
  else if (u==&huart2) rx_turns[1]++;
  else if (u==&huart3) rx_turns[2]++;
}
static uint16_t UART_CopyChunk(unsigned index, UART_HandleTypeDef *u, const uint8_t *buffer,
                               uint16_t capacity, uint8_t *scratch, uint16_t maximum, uint32_t now)
{
  uint32_t produced=UART_Produced(index,u,capacity,now);
  uint32_t start=rx_consumed[index], available=produced-start;
  uint16_t count=available>maximum?maximum:(uint16_t)available;
  for (uint16_t i=0U;i<count;++i) scratch[i]=buffer[(start+i)%capacity];
  /* DMA continues during the copy. Validate the entire source interval after
   * copying; only stable private bytes are ever passed into a parser. */
  uint32_t after=UART_Produced(index,u,capacity,now);
  if (rx_consumed[index]!=start || (uint32_t)(after-start)>=capacity) return 0U;
  if (available>count) rx_budget_hits++;
  return count;
}
static void IMU_Consume(uint32_t now)
{
  uint32_t began=HAL_GetTick();
  if (!(uart_recovery_pending & 1U)) {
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
  if(uart_recovery_pending&(1U<<index))return;
  uint32_t began=HAL_GetTick();
  uint8_t scratch[256];
  uint16_t count=UART_CopyChunk(index,u,buffer,sizeof(f9p_a_dma),scratch,sizeof(scratch),now);
  uint16_t i=0U;
  for(;i<count && (uint32_t)(HAL_GetTick()-began)<1U;++i) {
    zed_f9p_rx_byte(id,scratch[i],now);rx_consumed[index]++;
  }
  if(i<count)rx_budget_hits++;
}

static const char *RTK_State_Name(uint8_t s){return (s==3U)?"RTK_FIXED":(s==2U)?"RTK_FLOAT":(s==1U)?"GNSS":"NO_FIX";}
static void Dual_Gnss_Report(uint32_t now){const zed_f9p_stats_t*b=zed_f9p_stats(F9P_B);char line[384];uint32_t age=b->relpos_last_valid_count?(now-b->last_valid_tick_ms):UINT32_MAX;uint32_t fresh=zed_f9p_heading_is_fresh(F9P_B,now);int n=snprintf(line,sizeof(line),"DUAL_GNSS,count=%lu,valid_count=%lu,current_rel_valid=%u,current_heading_valid=%u,current_is_moving=%u,current_carr=%u,baseline_mm=%lu,rel_heading_1e5deg=%ld,vehicle_heading_1e5deg=%ld,last_valid_carr=%u,age_ms=%lu,fresh=%u\r\n",(unsigned long)b->nav_relposned_frames,(unsigned long)b->relpos_last_valid_count,(unsigned)b->relpos_valid,(unsigned)b->heading_valid,(unsigned)b->is_moving,(unsigned)b->rel_carr_soln,(unsigned long)b->last_valid_baseline_mm,(long)b->last_valid_rel_heading_1e5deg,(long)b->last_valid_vehicle_heading_1e5deg,(unsigned)b->last_valid_carr,(unsigned long)age,(unsigned)fresh);if(n>0&&(size_t)n<sizeof(line))USART1_Transmit(line,(uint16_t)n);}
static void RTK_Diag_Report(uint32_t now){const zed_f9p_stats_t*a=zed_f9p_stats(F9P_A),*b=zed_f9p_stats(F9P_B);char line[384];int n=snprintf(line,sizeof(line),"RTK_DIAG,A_pvt=%lu,A_fix=%u,A_ok=%u,A_diff=%u,A_carr=%u,A_state=%s,A_age=%lu,B_pvt=%lu,B_fix=%u,B_ok=%u,B_diff=%u,B_carr=%u,B_state=%s,B_age=%lu\r\n",(unsigned long)a->nav_pvt_frames,(unsigned)a->fix_type,(unsigned)a->gnss_fix_ok,(unsigned)a->diff_soln,(unsigned)a->carr_soln,RTK_State_Name(a->rtk_state),(unsigned long)(now-a->last_pvt_ms),(unsigned long)b->nav_pvt_frames,(unsigned)b->fix_type,(unsigned)b->gnss_fix_ok,(unsigned)b->diff_soln,(unsigned)b->carr_soln,RTK_State_Name(b->rtk_state),(unsigned long)(now-b->last_pvt_ms));if(n>0&&(size_t)n<sizeof(line))USART1_Transmit(line,(uint16_t)n);}
static void F9P_Diag_Report(uint32_t now)
{
  const zed_f9p_stats_t *a=zed_f9p_stats(F9P_A), *b=zed_f9p_stats(F9P_B);
  char a_hacc[24]={0},b_hacc[24]={0},line[400];
  /* Raw receiver accuracy remains visible even when the fusion integrity
   * checks reject that fix. It is NOT a covariance of the fused/DR pose. */
  if (a->nav_pvt_frames && (uint32_t)(now-a->last_pvt_ms)<=FUSION_GNSS_MAX_AGE_MS)
    localization_fmt_fixed(a_hacc,sizeof(a_hacc),(double)a->h_acc_mm*0.001,3);
  if (b->nav_pvt_frames && (uint32_t)(now-b->last_pvt_ms)<=FUSION_GNSS_MAX_AGE_MS)
    localization_fmt_fixed(b_hacc,sizeof(b_hacc),(double)b->h_acc_mm*0.001,3);
  int n=snprintf(line,sizeof(line),
      "F9P_DIAG,A_BYTES=%lu,A_PVT=%lu,A_ERR=%lu,A_RESTART=%lu,A_AGE=%lu,A_PVT_AGE=%lu,B_BYTES=%lu,B_PVT=%lu,B_ERR=%lu,B_RESTART=%lu,B_AGE=%lu,B_PVT_AGE=%lu,A_HACC=%s,B_HACC=%s,A_SV=%u,B_SV=%u\r\n",
      (unsigned long)a->rx_bytes,(unsigned long)a->nav_pvt_frames,
      (unsigned long)a->uart_error_count,(unsigned long)a->dma_restart_count,
      (unsigned long)(now-a->last_rx_ms),(unsigned long)(now-a->last_pvt_ms),
      (unsigned long)b->rx_bytes,(unsigned long)b->nav_pvt_frames,
      (unsigned long)b->uart_error_count,(unsigned long)b->dma_restart_count,
      (unsigned long)(now-b->last_rx_ms),(unsigned long)(now-b->last_pvt_ms),
      a_hacc,b_hacc,(unsigned)a->num_sv,(unsigned)b->num_sv);
  if(n>0 && (size_t)n<sizeof(line))USART1_Transmit(line,(uint16_t)n);
}

#if FUSION_DEBUG_OUTPUT_ENABLE
static void Report(uint32_t now){uint32_t key=__get_PRIMASK();__disable_irq();uint32_t lt=wheel_left.total,rt=wheel_right.total,ll=wheel_left.last_ms,rl=wheel_right.last_ms,lp=wheel_left.period_ms,rp=wheel_right.period_ms,lf=wheel_left.raw_fall,lrr=wheel_left.raw_rise,lw=wheel_left.reject_width,ldb=wheel_left.reject_debounce,ldup=wheel_left.duplicate_irq,rf=wheel_right.raw_fall,rrr=wheel_right.raw_rise,rw=wheel_right.reject_width,rdb=wheel_right.reject_debounce,rdup=wheel_right.duplicate_irq;if(key==0U)__enable_irq();uint32_t ld=lt-wheel_left.previous_total,rd=rt-wheel_right.previous_total;wheel_left.previous_total=lt;wheel_right.previous_total=rt;uint8_t lto=(lt==0U||(uint32_t)(now-ll)>=WHEEL_TIMEOUT_MS)?1U:0U,rto=(rt==0U||(uint32_t)(now-rl)>=WHEEL_TIMEOUT_MS)?1U:0U;uint32_t lmhz=lto?0U:(lp?1000000U/lp:ld*2000U),rmhz=rto?0U:(rp?1000000U/rp:rd*2000U);uint32_t lspd=(uint32_t)(((double)lmhz*METERS_PER_PULSE*1000000.0)+0.5),rspd=(uint32_t)(((double)rmhz*METERS_PER_PULSE*1000000.0)+0.5);uint64_t ldist=(uint64_t)(((double)lt*METERS_PER_PULSE*1000000000.0)+0.5),rdist=(uint64_t)(((double)rt*METERS_PER_PULSE*1000000000.0)+0.5);const imu_sample_t*i=yb_mra02_latest();const yb_mra02_stats_t*s=yb_mra02_stats();const zed_f9p_stats_t*sa=zed_f9p_stats(F9P_A),*sb=zed_f9p_stats(F9P_B);uint32_t lm=(uint32_t)(ldist/1000000000ULL),lnm=(uint32_t)(ldist%1000000000ULL),rm=(uint32_t)(rdist/1000000000ULL),rnm=(uint32_t)(rdist%1000000000ULL),seq=frame_seq++;char line[1200];int n=snprintf(line,sizeof(line),"IMU_WHEEL frame_seq=%lu ms=%lu imu_frames=%lu tx_error=%lu F9P_A_online=%u F9P_B_online=%u F9P_A_NAV_PVT=%lu F9P_B_NAV_PVT=%lu F9P_A_fixType=%u F9P_B_fixType=%u F9P_A_numSV=%u F9P_B_numSV=%u F9P_A_lat_e7=%ld F9P_A_lon_e7=%ld F9P_B_lat_e7=%ld F9P_B_lon_e7=%ld F9P_A_hAcc_mm=%lu F9P_A_vAcc_mm=%lu F9P_B_hAcc_mm=%lu F9P_B_vAcc_mm=%lu F9P_A_last_rx_ms=%lu F9P_B_last_rx_ms=%lu F9P_A_timeout=%lu F9P_B_timeout=%lu F9P_A_ck_err=%lu F9P_B_ck_err=%lu imu_state=%u imu_raw=%lu imu_quat=%lu imu_euler=%lu imu_crc_err=%lu ax_u=%ld ay_u=%ld az_u=%ld gx_u=%ld gy_u=%ld gz_u=%ld L_total=%lu L_Hz_milli=%lu L_speed_nm_s=%lu L_distance_m=%lu.%09lu L_timeout=%u R_total=%lu R_Hz_milli=%lu R_speed_nm_s=%lu R_distance_m=%lu.%09lu R_timeout=%u L_raw_fall=%lu L_raw_rise=%lu L_reject_width=%lu L_reject_debounce=%lu R_raw_fall=%lu R_raw_rise=%lu R_reject_width=%lu R_reject_debounce=%lu L_duplicate_irq=%lu R_duplicate_irq=%lu\r\n",(unsigned long)seq,(unsigned long)now,(unsigned long)s->valid_frame_count,(unsigned long)usart1_tx_error,(unsigned)sa->online,(unsigned)sb->online,(unsigned long)sa->nav_pvt_frames,(unsigned long)sb->nav_pvt_frames,(unsigned)sa->fix_type,(unsigned)sb->fix_type,(unsigned)sa->num_sv,(unsigned)sb->num_sv,(long)sa->lat_e7,(long)sa->lon_e7,(long)sb->lat_e7,(long)sb->lon_e7,(unsigned long)sa->h_acc_mm,(unsigned long)sa->v_acc_mm,(unsigned long)sb->h_acc_mm,(unsigned long)sb->v_acc_mm,(unsigned long)sa->last_rx_ms,(unsigned long)sb->last_rx_ms,(unsigned long)sa->timeout_events,(unsigned long)sb->timeout_events,(unsigned long)sa->checksum_errors,(unsigned long)sb->checksum_errors,(unsigned)i->state,(unsigned long)s->raw_frame_count,(unsigned long)s->quaternion_frame_count,(unsigned long)s->euler_frame_count,(unsigned long)s->checksum_error_count,(long)(i->accel_mps2[0]*1000000.0F),(long)(i->accel_mps2[1]*1000000.0F),(long)(i->accel_mps2[2]*1000000.0F),(long)(i->gyro_rps[0]*1000000.0F),(long)(i->gyro_rps[1]*1000000.0F),(long)(i->gyro_rps[2]*1000000.0F),(unsigned long)lt,(unsigned long)lmhz,(unsigned long)lspd,(unsigned long)lm,(unsigned long)lnm,(unsigned)lto,(unsigned long)rt,(unsigned long)rmhz,(unsigned long)rspd,(unsigned long)rm,(unsigned long)rnm,(unsigned)rto,(unsigned long)lf,(unsigned long)lrr,(unsigned long)lw,(unsigned long)ldb,(unsigned long)rf,(unsigned long)rrr,(unsigned long)rw,(unsigned long)rdb,(unsigned long)ldup,(unsigned long)rdup);if(n>0&&(size_t)n<sizeof(line))USART1_Transmit(line,(uint16_t)n);else usart1_tx_error++;Report_Dual_IMU(now);navigation_emit(now,yb_mra02_latest(),zed_f9p_stats(F9P_A),zed_f9p_stats(F9P_B),USART1_Transmit);}
#endif

static void Wheel_Update(wheel_counter_t*w,uint8_t level,uint32_t now){if(level!=w->last_level){if(level!=0U)w->raw_rise++;else w->raw_fall++;w->last_level=level;}if(level!=0U){w->low_samples=0U;if(w->stable_high!=0U)return;if(w->high_samples<WHEEL_STABLE_SAMPLES)w->high_samples++;if(w->high_samples<WHEEL_STABLE_SAMPLES)return;w->stable_high=1U;if(w->total!=0U&&(uint32_t)(now-w->last_ms)<WHEEL_DEBOUNCE_MS){w->reject_debounce++;return;}if(w->total!=0U)w->period_ms=now-w->last_ms;w->last_ms=now;w->total++;return;}if(w->stable_high==0U){if(w->high_samples!=0U){w->reject_width++;w->high_samples=0U;}return;}if(w->low_samples<WHEEL_STABLE_SAMPLES)w->low_samples++;if(w->low_samples>=WHEEL_STABLE_SAMPLES){w->stable_high=0U;w->high_samples=0U;w->low_samples=0U;}}
static void __attribute__((unused)) Wheel_Sample_1ms(uint32_t now){Wheel_Update(&wheel_left,(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET)?1U:0U,now);Wheel_Update(&wheel_right,(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_1)==GPIO_PIN_SET)?1U:0U,now);}
uint32_t wheel_left_pulses(void){return wheel_left.total;} uint32_t wheel_right_pulses(void){return wheel_right.total;} uint32_t wheel_left_rate(void){return wheel_left.period_ms?1000U/wheel_left.period_ms:0U;} uint32_t wheel_right_rate(void){return wheel_right.period_ms?1000U/wheel_right.period_ms:0U;}

static void SystemClock_Config(void){RCC_OscInitTypeDef o={0};RCC_ClkInitTypeDef c={0};HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);__HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)){}o.OscillatorType=RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_LSE;o.HSEState=RCC_HSE_ON;o.LSEState=RCC_LSE_ON;o.PLL.PLLState=RCC_PLL_ON;o.PLL.PLLSource=RCC_PLLSOURCE_HSE;o.PLL.PLLM=5;o.PLL.PLLN=160;o.PLL.PLLP=2;o.PLL.PLLQ=4;o.PLL.PLLR=2;o.PLL.PLLRGE=RCC_PLL1VCIRANGE_2;o.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;o.PLL.PLLFRACN=0;if(HAL_RCC_OscConfig(&o)!=HAL_OK)Error_Handler();c.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_D1PCLK1|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1;c.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;c.SYSCLKDivider=RCC_SYSCLK_DIV1;c.AHBCLKDivider=RCC_HCLK_DIV2;c.APB3CLKDivider=RCC_APB3_DIV2;c.APB1CLKDivider=RCC_APB1_DIV2;c.APB2CLKDivider=RCC_APB2_DIV2;c.APB4CLKDivider=RCC_APB4_DIV2;if(HAL_RCC_ClockConfig(&c,FLASH_LATENCY_4)!=HAL_OK)Error_Handler();RCC_PeriphCLKInitTypeDef pclk={0};pclk.PeriphClockSelection=RCC_PERIPHCLK_ADC|RCC_PERIPHCLK_FDCAN;pclk.FdcanClockSelection=RCC_FDCANCLKSOURCE_PLL2;pclk.PLL2.PLL2M=5U;pclk.PLL2.PLL2N=64U;pclk.PLL2.PLL2P=8U;pclk.PLL2.PLL2Q=4U;pclk.PLL2.PLL2R=2U;pclk.PLL2.PLL2RGE=RCC_PLL2VCIRANGE_2;pclk.PLL2.PLL2VCOSEL=RCC_PLL2VCOWIDE;pclk.PLL2.PLL2FRACN=0U;pclk.AdcClockSelection=RCC_ADCCLKSOURCE_PLL2;if(HAL_RCCEx_PeriphCLKConfig(&pclk)!=HAL_OK){g_boot_fault_code=0xDA08U;g_boot_hal_status=HAL_ERROR;Error_Handler();}}
static void GPIO_Init(void){GPIO_InitTypeDef g={0};__HAL_RCC_GPIOA_CLK_ENABLE();g.Pin=GPIO_PIN_2;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_NOPULL;g.Speed=GPIO_SPEED_FREQ_HIGH;HAL_GPIO_Init(GPIOA,&g);}
static void DMA_Init(void){__HAL_RCC_DMA1_CLK_ENABLE();HAL_NVIC_SetPriority(DMA1_Stream0_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);HAL_NVIC_SetPriority(DMA1_Stream1_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);HAL_NVIC_SetPriority(DMA1_Stream2_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);HAL_NVIC_SetPriority(DMA1_Stream3_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);HAL_NVIC_SetPriority(DMA1_Stream4_IRQn,2,0);HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);}
static void UART_Init(UART_HandleTypeDef*u,USART_TypeDef*i,uint32_t baud){u->Instance=i;u->Init.BaudRate=baud;u->Init.WordLength=UART_WORDLENGTH_8B;u->Init.StopBits=UART_STOPBITS_1;u->Init.Parity=UART_PARITY_NONE;u->Init.Mode=UART_MODE_TX_RX;u->Init.HwFlowCtl=UART_HWCONTROL_NONE;u->Init.OverSampling=UART_OVERSAMPLING_16;u->Init.OneBitSampling=UART_ONE_BIT_SAMPLE_DISABLE;u->Init.ClockPrescaler=UART_PRESCALER_DIV1;if(HAL_UART_Init(u)!=HAL_OK){g_boot_hal_status=HAL_ERROR;g_boot_fault_code=(i==USART2)?0xE202U:((i==USART3)?0xE303U:((i==USART6)?0xE606U:((i==UART8)?0xE808U:0xE101U)));Error_Handler();}}
static void IWDG_Init(void){hiwdg1.Instance=IWDG1;hiwdg1.Init.Prescaler=IWDG_PRESCALER_64;hiwdg1.Init.Window=4095;hiwdg1.Init.Reload=2000;if(HAL_IWDG_Init(&hiwdg1)!=HAL_OK)Error_Handler();}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *u)
{
  if (u == &huart1 && tx_busy) tx_done = 1U;
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u)
{
  uint8_t mask=0U;
  if (u == &huart1) { if (tx_busy) tx_error=1U; usart1_tx_error++; }
  else if (u == &huart6) mask=1U;
  else if (u == &huart2) mask=2U;
  else if (u == &huart3) mask=4U;
  if(mask) {
    uint32_t key=__get_PRIMASK();__disable_irq();
    uart_recovery_pending|=mask;
    if(!key)__enable_irq();
  }
}
static void UART_Recover(void)
{
  static uint32_t retry_at;
  uint32_t now=HAL_GetTick();
  if ((int32_t)(now-retry_at)<0) {
    if (uart_recovery_pending & 1U) yb_mra02_context_init(&imu1_context);
    if (uart_recovery_pending & 2U) zed_f9p_reset_stream(F9P_A);
    if (uart_recovery_pending & 4U) zed_f9p_reset_stream(F9P_B);
    return;
  }
  uint32_t key=__get_PRIMASK(); __disable_irq();
  uint8_t pending=uart_recovery_pending; uart_recovery_pending=0U;
  if (!key) __enable_irq();
  for (unsigned i=0U; i<3U; ++i) {
    uint8_t mask=(uint8_t)(1U<<i);
    if (!(pending & mask)) continue;
    UART_HandleTypeDef *u=i==0U?&huart6:(i==1U?&huart2:&huart3);
    uint8_t *buffer=i==0U?imu_dma:(i==1U?f9p_a_dma:f9p_b_dma);
    uint16_t size=i==0U?sizeof(imu_dma):sizeof(f9p_a_dma);
    (void)HAL_UART_DMAStop(u);
    rx_turns[i]=rx_consumed[i]=0U; rx_seen[i]=0U;
    if (i==0U) { usart6_dma_pos=0U; yb_mra02_context_init(&imu1_context); }
    else {
      f9p_id_t id=i==1U?F9P_A:F9P_B;
      zed_f9p_stats_t *stats=(zed_f9p_stats_t *)zed_f9p_stats(id);
      stats->uart_error_count++;
      zed_f9p_reset_stream(id);
    }
    __HAL_UART_CLEAR_FLAG(u,UART_CLEAR_OREF|UART_CLEAR_NEF|UART_CLEAR_PEF|UART_CLEAR_FEF);
    if (HAL_UART_Receive_DMA(u,buffer,size)==HAL_OK) {
      if (i) ((zed_f9p_stats_t *)zed_f9p_stats(i==1U?F9P_A:F9P_B))->dma_restart_count++;
    } else {
      /* Retry once per 100 ms, sensor remains invalid. */
      retry_at=now+100U;
      key=__get_PRIMASK(); __disable_irq(); uart_recovery_pending|=mask;
      if (!key) __enable_irq();
    }
  }
}
void Error_Handler(void){__disable_irq();for(;;){}}

#if FUSION_DEBUG_OUTPUT_ENABLE
static void Report_Dual_IMU(uint32_t now){const imu_sample_t*a=yb_mra02_get_state(&imu1_context);const imu_sample_t*b=yb_mra02_get_state(&imu2_context);char line[320];int n=snprintf(line,sizeof(line),"DUAL_IMU ms=%lu imu1_valid=%u imu1_ax_u=%ld imu1_ay_u=%ld imu1_az_u=%ld imu1_gx_u=%ld imu1_gy_u=%ld imu1_gz_u=%ld imu2_valid=%u imu2_ax_u=%ld imu2_ay_u=%ld imu2_az_u=%ld imu2_gx_u=%ld imu2_gy_u=%ld imu2_gz_u=%ld uart8_rx_bytes=%lu imu2_frame_ok=%lu\r\n",(unsigned long)now,(unsigned)(a->state==SENSOR_ONLINE),(long)(a->accel_mps2[0]*1000000.0F),(long)(a->accel_mps2[1]*1000000.0F),(long)(a->accel_mps2[2]*1000000.0F),(long)(a->gyro_rps[0]*1000000.0F),(long)(a->gyro_rps[1]*1000000.0F),(long)(a->gyro_rps[2]*1000000.0F),(unsigned)(b->state==SENSOR_ONLINE),(long)(b->accel_mps2[0]*1000000.0F),(long)(b->accel_mps2[1]*1000000.0F),(long)(b->accel_mps2[2]*1000000.0F),(long)(b->gyro_rps[0]*1000000.0F),(long)(b->gyro_rps[1]*1000000.0F),(long)(b->gyro_rps[2]*1000000.0F),(unsigned long)uart8_rx_bytes,(unsigned long)imu2_frame_ok);if(n>0&&(size_t)n<sizeof(line))USART1_Transmit(line,(uint16_t)n);else usart1_tx_error++;}
#endif

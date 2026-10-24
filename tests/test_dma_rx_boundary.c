#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "runtime_budget.h"
typedef struct {uint32_t remaining,flag;} DMA_HandleTypeDef;
typedef struct {DMA_HandleTypeDef *hdmarx;} UART_HandleTypeDef;
static DMA_HandleTypeDef dma[4];static UART_HandleTypeDef huart1;
static uint8_t uart1_rx_dma[RUNTIME_UART_RX_DMA_BYTES],uart1_rx_resync,uart1_rx_seen;
static uint64_t uart1_rx_poll_us,mock_times[128];static unsigned time_index;
static int probe_stream;static unsigned stream_resets;
static uint32_t HAL_GetTick(void){return 0;}
static int pps_pa15_clock_ready(void){return 1;}
static uint64_t pps_pa15_clock_us(void){assert(time_index<128);return mock_times[time_index++];}
static void wire_v3_stream_init(int *stream){(void)stream;stream_resets++;}
static uint32_t uart1_rx_consumed;static volatile uint32_t uart1_rx_turns;
static uint32_t rx_consumed[3],rx_turns[3],rx_poll_ms[3],rx_budget_hits,rx_overruns;
static uint8_t rx_seen[3],rx_resync[3];static runtime_rx_diagnostics_t uart_rx_diagnostics[4];
static unsigned masked,flags_reads,unstable_on,parser_resets;static int imu1_context;
enum {F9P_A,F9P_B};
static uint32_t __get_PRIMASK(void){return masked;}
static void __disable_irq(void){masked=1;}
static void __enable_irq(void){masked=0;}
static uint32_t flag(DMA_HandleTypeDef *d){assert(masked);flags_reads++;if(unstable_on&&flags_reads>=unstable_on)return flags_reads&1U;return d->flag;}
static uint32_t mock_remaining(DMA_HandleTypeDef *d){assert(masked);return d->remaining;}
#define __HAL_DMA_GET_FLAG(d,i) flag(d)
#define __HAL_DMA_GET_TC_FLAG_INDEX(d) 0
#define __HAL_DMA_GET_COUNTER(d) mock_remaining(d)
static void yb_mra02_context_init(int *ctx){(void)ctx;parser_resets++;}
static void zed_f9p_reset_stream(int source){assert(source==F9P_A||source==F9P_B);parser_resets++;}
#include "production_dma_rx_observation.inc"
static void reset(void){memset(dma,0,sizeof dma);memset(rx_consumed,0,sizeof rx_consumed);memset(rx_turns,0,sizeof rx_turns);memset(rx_seen,0,sizeof rx_seen);memset(rx_resync,0,sizeof rx_resync);memset(uart_rx_diagnostics,0,sizeof uart_rx_diagnostics);memset(rx_poll_ms,0,sizeof rx_poll_ms);rx_budget_hits=rx_overruns=uart1_rx_consumed=uart1_rx_turns=uart1_rx_resync=uart1_rx_seen=0;uart1_rx_poll_us=0;time_index=stream_resets=0;memset(mock_times,0,sizeof mock_times);masked=flags_reads=unstable_on=parser_resets=0;huart1.hdmarx=&dma[0];dma[0].remaining=sizeof uart1_rx_dma;}
int main(void){
 _Static_assert(RUNTIME_UART_RX_DMA_BYTES==1024,"production capacity changed; revisit physical boundary tests");
 assert(runtime_rx_guard_us(256)==2000&&runtime_rx_guard_us(1024)==8000&&RUNTIME_RX_MAX_POLL_GAP_US==8000);
 reset();uint32_t out=999;assert(Probe_Produced(&out)&&out==0&&!masked);
 dma[0].remaining=0;assert(Probe_Produced(&out)&&out==1024); /* terminal NDTR before TC */
 dma[0].flag=1;assert(Probe_Produced(&out)&&out==1024); /* terminal NDTR after TC */
 dma[0].remaining=1000;assert(Probe_Produced(&out)&&out==1048); /* reload, IRQ pending */
 uart1_rx_turns=1;dma[0].flag=0;assert(Probe_Produced(&out)&&out==1048); /* callback accounted */
 masked=1;assert(Probe_Produced(&out)&&masked==1);masked=0;
 reset();unstable_on=1;out=777;assert(!Probe_Produced(&out)&&out==777&&uart1_rx_resync&&rx_overruns==1&&uart_rx_diagnostics[0].unstable==1);
 assert(!uart_rx_diagnostics[0].zero_delta_events); /* unknown snapshot is not known-empty */
 reset();dma[0].remaining=1025;assert(!Probe_Produced(&out)&&rx_overruns==1);
 reset();UART_HandleTypeDef sensor={&dma[1]};dma[1].remaining=256;rx_seen[0]=1;rx_poll_ms[0]=0;
 int valid=0;assert(UART_Produced(0,&sensor,256,22,&valid)==0&&valid&&rx_overruns==1);
 assert(uart_rx_diagnostics[1].poll_gap==1&&uart_rx_diagnostics[1].zero_delta_events==1&&!uart_rx_diagnostics[0].events);
 reset();uint8_t source[256],scratch[64];memset(source,0x45,sizeof source);dma[1].remaining=192;unstable_on=3;
 assert(!UART_CopyChunk(0,&sensor,source,256,scratch,64,1)); /* second snapshot races TC */
 assert(rx_overruns==1&&rx_resync[0]&&uart_rx_diagnostics[1].unstable==1);
 unstable_on=0;flags_reads=0;assert(!UART_CopyChunk(0,&sensor,source,256,scratch,64,2)&&parser_resets==1&&rx_consumed[0]==64);
 assert(!UART_CopyChunk(0,&sensor,source,256,scratch,64,3));
 for(unsigned port=0;port<3;port++){
  unsigned cap=port?1024U:256U;reset();dma[1].remaining=cap;rx_seen[port]=1;
  assert(UART_Produced(port,&sensor,(uint16_t)cap,cap*10000U/115200U,&valid)==0&&valid);
  assert(rx_overruns==1&&uart_rx_diagnostics[port+1].poll_gap==1&&uart_rx_diagnostics[port+1].zero_delta_events==1);
  for(unsigned other=0;other<4;other++)if(other!=port+1)assert(!uart_rx_diagnostics[other].events);
  reset();dma[1].remaining=cap;rx_turns[port]=1;
  assert(UART_Produced(port,&sensor,(uint16_t)cap,1,&valid)==cap&&valid);
  assert(rx_overruns==1&&uart_rx_diagnostics[port+1].capacity==1);
 }
 for(unsigned port=0;port<3;port++){
  reset();unsigned cap=port?1024U:256U;uint8_t sensor_source[1024]={0};dma[1].remaining=cap;
  mock_times[0]=0;mock_times[1]=port?180000U:50000U; /* HAL tick remains0 */
  assert(!UART_CopyChunk(port,&sensor,sensor_source,(uint16_t)cap,scratch,64,0));
  assert(rx_overruns==1&&rx_resync[port]&&uart_rx_diagnostics[port+1].copy_unsafe==1);
 }
 /* Execute actual Probe_Read reanchor/control flow, not a copied planner. */
 reset();uint8_t host_scratch[64];uart1_rx_seen=1;mock_times[0]=100;unstable_on=1;
 assert(!Probe_Read(host_scratch,64)&&uart1_rx_resync&&rx_overruns==1);
 unstable_on=0;flags_reads=0;time_index=0;mock_times[0]=200;mock_times[1]=201;
 dma[0].remaining=960;assert(!Probe_Read(host_scratch,64));
 assert(uart1_rx_seen&&uart1_rx_poll_us==200&&!uart1_rx_resync&&uart1_rx_consumed==64);
 flags_reads=time_index=0;mock_times[0]=8200;mock_times[1]=8201;
 assert(!Probe_Read(host_scratch,64)&&rx_overruns==2&&uart_rx_diagnostics[0].poll_gap==1&&uart_rx_diagnostics[0].zero_delta_events==1);
 reset();uart1_rx_seen=1;mock_times[0]=1;mock_times[1]=2;mock_times[2]=20481;
 assert(!Probe_Read(host_scratch,64)&&rx_overruns==1&&uart_rx_diagnostics[0].copy_unsafe==1);
 reset();uart1_rx_seen=1;mock_times[0]=1;mock_times[1]=2;unstable_on=3;dma[0].remaining=960;
 assert(!Probe_Read(host_scratch,64)&&uart1_rx_resync&&rx_overruns==1&&!uart1_rx_consumed);
 reset();uart1_rx_seen=1;dma[0].remaining=824;mock_times[0]=1;mock_times[1]=2;mock_times[2]=3;
 memset(uart1_rx_dma,0x63,sizeof uart1_rx_dma);assert(Probe_Read(host_scratch,64)==64&&uart1_rx_consumed==64&&host_scratch[63]==0x63&&!rx_overruns);
 reset();uint32_t consumed=0,hits=0,over=0;uint64_t prev=0;uint8_t seen=1;runtime_rx_diagnostics_t d={0};
 assert(runtime_rx_batch_diagnosed(0,&consumed,2001,2001,&prev,&seen,1024,64,&over,&hits,&d)==0&&!over); /* old false-empty guard boundary */
 assert(runtime_rx_batch_diagnosed(799,&consumed,7999,7999,&prev,&seen,1024,64,&over,&hits,&d)==64&&!over&&hits==1);
 consumed=799;prev=0;assert(!runtime_rx_batch_diagnosed(799,&consumed,8000,8000,&prev,&seen,1024,64,&over,&hits,&d)&&over==1&&d.zero_delta_events==1);
 consumed=0;prev=8000;assert(!runtime_rx_batch_diagnosed(1024,&consumed,9000,9000,&prev,&seen,1024,64,&over,&hits,&d)&&d.capacity==1);
 consumed=0;prev=0;assert(!runtime_rx_batch_diagnosed(0,&consumed,20480,20480,&prev,&seen,1024,64,&over,&hits,&d)&&d.poll_gap==2); /* hidden multiple wraps */
 assert(!runtime_rx_copy_safe(0,0,1024,0,20480,&d)&&d.copy_unsafe==1); /* modulo count alone looks safe */
 assert(runtime_rx_copy_safe(1023,0,1024,0,7999,&d));assert(!runtime_rx_copy_safe(1024,0,1024,0,1,&d));
 assert(!runtime_rx_copy_safe(1,0,1024,10,9,&d)&&d.clock_reversal==1);
 uint32_t count=99;assert(!runtime_dma_observation(0,0,1024,1,1024,&count)&&count==99);
 assert(!runtime_dma_observation(0,0,1025,0,1024,&count));
 /* Same2.001ms/200-byte observation fails closed for the original256B
  * geometry, succeeds with the physically enlarged ring, still copies64B. */
 consumed=over=hits=0;prev=0;seen=1;
 assert(!runtime_rx_batch(200,&consumed,2001,2001,&prev,&seen,256,64,&over,&hits)&&over==1);
 consumed=over=hits=0;prev=0;seen=1;
 assert(runtime_rx_batch(200,&consumed,2001,2001,&prev,&seen,1024,64,&over,&hits)==64&&!over);
 consumed=UINT32_MAX-20U;prev=100;seen=1;over=hits=0;
 assert(runtime_rx_batch(20,&consumed,101,101,&prev,&seen,1024,64,&over,&hits)==41&&!over);
 assert(runtime_rx_copy_safe(20,UINT32_MAX-20U,1024,0,1,&d));
 consumed=0;seen=0;prev=0;over=0;
 assert(!runtime_rx_batch(0,&consumed,0,8000,&prev,&seen,1024,64,&over,&hits)&&over==1);
 /* Full physical1M RX is safe at500us/64B service;1000us/64B service
  * cannot sustain100kB/s. Added ring capacity never hides that overload. */
 for(unsigned interval=500;interval<=1000;interval+=500){consumed=over=hits=0;seen=1;prev=0;memset(&d,0,sizeof d);
  for(unsigned us=interval;us<=50000;us+=interval){uint32_t n=runtime_rx_batch_diagnosed(us/10,&consumed,us,us,&prev,&seen,1024,64,&over,&hits,&d);assert(n<=64);consumed+=n;}
  if(interval==500)assert(!over);else assert(over&&d.capacity);
 }
 puts("production snapshots/copy fail-closed, per-port empty reasons,1024B/8000us capacity and physical-rate overload passed");return 0;
}

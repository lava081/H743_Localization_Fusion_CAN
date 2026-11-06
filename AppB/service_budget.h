#ifndef APP_B_SERVICE_BUDGET_H
#define APP_B_SERVICE_BUDGET_H
#include <stdint.h>
/* HSI64MHz; H743 USART RX FIFO16 *10bits/1Mbaud =160us from empty.
 * These software budgets retain60us headroom and are not measured WCET. */
#define APP_B_RX_GAP_CYCLES 6400U /*100us for all work between FIFO drains. */
#define APP_B_TASK_CYCLES 3200U   /*50us maximum non-preemptible task hook. */
typedef struct {
  uint32_t rx_errors,rx_gap_exceeded,task_exceeded,max_rx_gap_cycles,max_task_cycles;
  uint8_t task_suspended;
} app_b_service_budget_t;
static inline uint8_t app_b_rx_gap(app_b_service_budget_t *s,uint32_t elapsed)
{
  if(elapsed>s->max_rx_gap_cycles)s->max_rx_gap_cycles=elapsed;
  if(elapsed<=APP_B_RX_GAP_CYCLES)return 0;
  s->rx_gap_exceeded++;return 1;
}
static inline void app_b_task_elapsed(app_b_service_budget_t *s,uint32_t elapsed)
{
  if(elapsed>s->max_task_cycles)s->max_task_cycles=elapsed;
  if(elapsed>APP_B_TASK_CYCLES){s->task_exceeded++;s->task_suspended=1;}
}
#endif

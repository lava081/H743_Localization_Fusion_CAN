#ifndef RUNTIME_BUDGET_H
#define RUNTIME_BUDGET_H
#include <stddef.h>
#include <stdint.h>

/* Deadlines and ages use modulo uint32 ticks; periods must be < 2^31 ms. */
int runtime_cycle_sample_valid(uint32_t cycles, uint32_t elapsed_ms, uint32_t core_hz);
int runtime_due(uint32_t now, uint32_t *next, uint32_t period, uint32_t *skipped);
uint16_t runtime_dma_position(uint32_t remaining, uint16_t capacity);
uint32_t runtime_dma_total(uint32_t turns, uint32_t remaining, uint16_t capacity, int transfer_complete_pending);

/* Exact production USART1 RX batch plan. Sample the same TIM2 monotonic clock
 * before and after the DMA observation, never a quantized HAL millisecond
 * loop timestamp. current_after - previous_before conservatively encloses
 * the complete interval between observations; save current_before.
 * A >=2000us unobserved gap remains ambiguous at1M/256B and is discarded even
 * if modulo DMA looks plausible, including count0 after a hidden full wrap.
 * A long partial frame spanning healthy polls is not an idle timeout. */
#define RUNTIME_RX_MAX_POLL_GAP_US UINT64_C(2000)
int runtime_rx_copy_valid(uint32_t produced_after,uint32_t copy_start,uint16_t capacity);
uint32_t runtime_rx_batch(uint32_t produced,uint32_t *consumed,uint64_t before_us,
  uint64_t after_us,uint64_t *previous_poll_us,uint8_t *seen,uint16_t capacity,uint16_t budget,
  uint32_t *overruns,uint32_t *budget_hits);
#define RUNTIME_TX_SLOTS 4U
#define RUNTIME_TX_MAX_BYTES 1280U
/* Credit is separate from per-slot payload size. A full diagnostic must fit
 * beside the 512-byte localization reservation, including phase headroom.
 * This changes only finite burst credit, not storage or sustained line rate. */
#define RUNTIME_TX_BURST_BYTES 2048U
#define RUNTIME_TX_MAX_AGE_MS 150U
/* 2026-10-23 user authorizes USART1 output up to 1M, 8N1. GNSS/IMU
 * UARTs remain independent at 115200; derive output wire/admission from one rate. */
#define RUNTIME_UART_BAUD 1000000U
#define RUNTIME_UART_WIRE_BYTES_PER_SECOND (RUNTIME_UART_BAUD / 10U)
#define RUNTIME_UART_BYTES_PER_SECOND (RUNTIME_UART_WIRE_BYTES_PER_SECOND * 9U / 10U)
#define RUNTIME_LOCALIZATION_RESERVE_BYTES 512U

/* Latest-only report admission: failed enqueue never acknowledges a mapping.
 * Retry spacing100ms; accepted unchanged mappings refresh every1000ms. */
typedef struct {
  uint64_t accepted_sequence;
  uint32_t last_attempt_ms;
  uint8_t attempted,accepted;
} runtime_report_tracker_t;

typedef struct {
  uint32_t enqueued_ms;
  uint16_t length;
  uint8_t kind; /* main-owned metadata, never inferred by decoding normal wire */
  uint8_t data[RUNTIME_TX_MAX_BYTES];
} runtime_tx_slot_t;
typedef struct {
  runtime_tx_slot_t slots[RUNTIME_TX_SLOTS];
  uint8_t head, tail, count, in_flight;
  uint8_t tracked_report_kind;
  runtime_report_tracker_t *report_tracker;
  uint32_t credit_millibytes, credit_ms;
  uint32_t accepted, completed, full_drops, stale_drops, rate_drops, invalid_drops, errors;
  uint32_t max_start_age_ms;
} runtime_tx_queue_t;
/* Main-loop-owned queue. IRQ completion only raises a flag in main.c. */
void runtime_tx_init(runtime_tx_queue_t *q, uint32_t now);
void runtime_tx_watch_report(runtime_tx_queue_t *,uint8_t kind,runtime_report_tracker_t *);
int runtime_tx_push(runtime_tx_queue_t *q, const void *data, size_t length,
                    uint32_t now, int localization);
/* Urgent insert is after a physically in-flight slot and before pending
 * telemetry. It uses the same four slots and existing credit/reservation. */
int runtime_tx_push_urgent(runtime_tx_queue_t *q, const void *data, size_t length,
                           uint32_t now);
void runtime_tx_purge_pending(runtime_tx_queue_t *);
void runtime_tx_mark_started(runtime_tx_queue_t *q);
int runtime_tx_push_tagged(runtime_tx_queue_t *,const void *,size_t,uint32_t,int,uint8_t);
int runtime_tx_push_urgent_tagged(runtime_tx_queue_t *,const void *,size_t,uint32_t,uint8_t);
const runtime_tx_slot_t *runtime_tx_front(runtime_tx_queue_t *q, uint32_t now);
void runtime_tx_complete(runtime_tx_queue_t *q, int success);
int runtime_report_due(const runtime_report_tracker_t *,uint32_t now,uint64_t sequence);
void runtime_report_attempt(runtime_report_tracker_t *,uint32_t now,uint64_t sequence,int accepted);
#endif

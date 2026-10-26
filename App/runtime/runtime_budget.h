#ifndef RUNTIME_BUDGET_H
#define RUNTIME_BUDGET_H
#include <stddef.h>
#include <stdint.h>

/* Deadlines and ages use modulo uint32 ticks; periods must be < 2^31 ms. */
int runtime_cycle_sample_valid(uint32_t cycles, uint32_t elapsed_ms, uint32_t core_hz);
/* Discard already missed report periods immediately, retaining only latest due. */
void runtime_report_roll_due(uint32_t,uint32_t *,uint32_t,uint32_t *);
int runtime_due(uint32_t now, uint32_t *next, uint32_t period, uint32_t *skipped);
uint16_t runtime_dma_position(uint32_t remaining, uint16_t capacity);
uint32_t runtime_dma_total(uint32_t turns, uint32_t remaining, uint16_t capacity, int transfer_complete_pending);

/* USART1 DMA stores one byte per 8N1 character. Preserve sync6's guard
 * occupancy ratio: 2000us at256B = 25/32 of the physical ring period.
 * At1M,1024B lasts10240us; guard8000us leaves224B/2240us of headroom.
 * Processing still copies at most64B per poll. This is finite burst capacity,
 * not a promise to consume a sustained100kB/s with a slower main loop. */
#define RUNTIME_UART_RX_DMA_BYTES 1024U
#define RUNTIME_RX_GUARD_NUMERATOR 25U
#define RUNTIME_RX_GUARD_DENOMINATOR 32U
#define RUNTIME_RX_MAX_POLL_GAP_US (UINT64_C(10000000)*RUNTIME_UART_RX_DMA_BYTES*RUNTIME_RX_GUARD_NUMERATOR/(RUNTIME_UART_BAUD*RUNTIME_RX_GUARD_DENOMINATOR))
enum { RUNTIME_RX_CAPACITY=1U, RUNTIME_RX_CLOCK=2U,
 RUNTIME_RX_SNAPSHOT_GAP=4U, RUNTIME_RX_POLL_GAP=8U,
 RUNTIME_RX_COPY_UNSAFE=16U, RUNTIME_RX_SNAPSHOT_UNSTABLE=32U };
/* RAM-only, main-owned. events matches aggregate overrun contributions;
 * reason counts may overlap. observed_unread is NOT measured lost bytes.
 * Port order in main:0 USART1 host,1 USART6 IMU,2 USART2 A,3 USART3 B. */
typedef struct {
 uint32_t events,capacity,clock_reversal,snapshot_gap,poll_gap,copy_unsafe;
 uint32_t unstable,zero_delta_events,observed_unread,last_reason,last_unread;
 uint64_t last_before_us,last_after_us;
} runtime_rx_diagnostics_t;
uint64_t runtime_rx_guard_us(uint16_t capacity);
void runtime_rx_record(runtime_rx_diagnostics_t *,uint32_t,uint32_t,uint64_t,uint64_t);
int runtime_dma_observation(uint32_t turns,uint32_t tc_before,uint32_t remaining,
 uint32_t tc_after,uint16_t capacity,uint32_t *produced);
int runtime_rx_copy_valid(uint32_t produced_after,uint32_t copy_start,uint16_t capacity);
int runtime_rx_copy_safe(uint32_t,uint32_t,uint16_t,uint64_t,uint64_t,runtime_rx_diagnostics_t *);
int runtime_rx_copy_safe_limit(uint32_t,uint32_t,uint16_t,uint64_t,uint64_t,uint64_t,runtime_rx_diagnostics_t *);
uint32_t runtime_rx_batch_diagnosed(uint32_t,uint32_t *,uint64_t,uint64_t,uint64_t *,uint8_t *,
 uint16_t,uint16_t,uint32_t *,uint32_t *,runtime_rx_diagnostics_t *);
uint32_t runtime_rx_batch(uint32_t produced,uint32_t *consumed,uint64_t before_us,
 uint64_t after_us,uint64_t *previous_poll_us,uint8_t *seen,uint16_t capacity,uint16_t budget,
 uint32_t *overruns,uint32_t *budget_hits);
#define RUNTIME_TX_SLOTS 4U
#define RUNTIME_TX_MAX_BYTES 1280U
/* Credit is separate from per-slot payload size. A full diagnostic must fit
 * beside the961-byte localization generation reservation, including phase headroom.
 * This changes only finite burst credit, not storage or sustained line rate. */
#define RUNTIME_TX_BURST_BYTES 2048U
#define RUNTIME_TX_MAX_AGE_MS 150U
/* 2026-10-23 user authorizes USART1 output up to 1M, 8N1. GNSS/IMU
 * UARTs remain independent at 115200; derive output wire/admission from one rate. */
#define RUNTIME_UART_BAUD 1000000U
#define RUNTIME_UART_WIRE_BYTES_PER_SECOND (RUNTIME_UART_BAUD / 10U)
#define RUNTIME_UART_BYTES_PER_SECOND (RUNTIME_UART_WIRE_BYTES_PER_SECOND * 9U / 10U)
#define RUNTIME_LOCALIZATION_RESERVE_BYTES 961U /* REF231+LOC133+TIMED516+HEAD81, three slots. */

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
  uint8_t group; /* finite atomic generation; 0 means independent report */
  uint8_t prefix_kind; /* preceding delimited frame in this same physical TX */
} runtime_tx_slot_t;
typedef struct {
  runtime_tx_slot_t slots[RUNTIME_TX_SLOTS];
  uint8_t head, tail, count, in_flight;
  uint8_t tracked_report_kind;
  runtime_report_tracker_t *report_tracker;
  uint32_t credit_millibytes, credit_ms;
  uint32_t accepted, completed, full_drops, stale_drops, rate_drops, invalid_drops, errors;
  uint32_t max_start_age_ms;
  uint8_t active_group; /* main-owned; protects the tail of a started generation */
} runtime_tx_queue_t;
typedef struct { const void *data; size_t length; uint8_t kind,group; } runtime_tx_item_t;
/* Retryable critical admission: no counters for temporary full/credit pressure;
 * producer owns a finite expiry and accounts an actual discarded generation.
 * All items commit together in main; no IRQ mutates slot metadata. priority is
 * only allowed for a single bounded probe. */
int runtime_tx_report_ready(runtime_tx_queue_t *,size_t,uint32_t);
int runtime_tx_try_batch(runtime_tx_queue_t *,const runtime_tx_item_t *,size_t,uint32_t,int);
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

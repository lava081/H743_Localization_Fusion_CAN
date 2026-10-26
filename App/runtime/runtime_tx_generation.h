#ifndef RUNTIME_TX_GENERATION_H
#define RUNTIME_TX_GENERATION_H
/* Public UART contract (workspace root):
 * yinxicar-tree-support-main/protocol/h743/v3/h743.proto.
 * REF+LOC is two standard Protobuf/COBS frames in one physical TX buffer,
 * not a new payload or envelope. */
#include "runtime_budget.h"
#include "wire_schema_generated.h"
/* Bounds include protobuf maxima, envelope, CRC, worst-case COBS and delimiter. */
#define RUNTIME_LOC_WIRE_BYTES 133U
#define RUNTIME_CLOCK_REF_WIRE_BYTES 231U
#define RUNTIME_REF_LOC_WIRE_BYTES (RUNTIME_CLOCK_REF_WIRE_BYTES+RUNTIME_LOC_WIRE_BYTES)
#define RUNTIME_TIMED_WIRE_BYTES 516U
#define RUNTIME_HEAD_WIRE_BYTES 81U
#define RUNTIME_GENERATION_WIRE_BYTES (RUNTIME_REF_LOC_WIRE_BYTES+RUNTIME_TIMED_WIRE_BYTES+RUNTIME_HEAD_WIRE_BYTES)
#define RUNTIME_PROBE_WIRE_BYTES 59U
#define RUNTIME_GENERATION_DEADLINE_MS 50U
#define RUNTIME_PAIR_DEADLINE_US UINT64_C(20000)
typedef struct {
  uint8_t loc[RUNTIME_REF_LOC_WIRE_BYTES],timed[RUNTIME_TIMED_WIRE_BYTES],heading[RUNTIME_HEAD_WIRE_BYTES];
  uint16_t length[3];
  uint32_t born_ms,expired_generations,invalid_generations,cancelled_generations;
  uint32_t pair_deadline_misses; /* RAM audit only, not an exported wire counter */
  uint64_t loc_started_us;
  uint8_t pending,next_group,active_group,prefix_kind;
} runtime_tx_generation_t;
typedef struct {
  uint8_t data[RUNTIME_PROBE_WIRE_BYTES];
  uint32_t born_ms,expired,superseded;
  uint8_t pending;
} runtime_probe_pending_t;
/* First slot contains CLOCK_REF -> LOC (two delimited wire frames), then
 * TIMED -> HEAD. Still three slots, leaving the fourth for urgent probes.
 * prefix_kind is CLOCK_REF or 0 for explicitly unqualified fallback LOC. */
int runtime_tx_generation_offer(runtime_tx_generation_t *,runtime_tx_queue_t *,
  const uint8_t *,size_t,const uint8_t *,size_t,const uint8_t *,size_t,uint32_t,uint8_t prefix_kind);
int runtime_tx_generation_admit(runtime_tx_generation_t *,runtime_tx_queue_t *,uint32_t);
void runtime_tx_generation_cancel(runtime_tx_generation_t *,runtime_tx_queue_t *);
/* Audit pairing latency from LOC start. Once LOC starts, its TIMED/HEAD
 * remainder is retained despite scheduling age; this is not a hard WCET bound. */
int runtime_tx_generation_start(runtime_tx_generation_t *,const runtime_tx_slot_t *,uint64_t);
void runtime_tx_generation_completed(runtime_tx_generation_t *,const runtime_tx_slot_t *,uint64_t);
int runtime_probe_offer(runtime_probe_pending_t *,runtime_tx_queue_t *,
  const wire_v3_header_t *,const wire_payload_probe_reply_t *,uint32_t);
int runtime_probe_admit(runtime_probe_pending_t *,runtime_tx_queue_t *,uint32_t);
void runtime_probe_cancel(runtime_probe_pending_t *,runtime_tx_queue_t *);
/* Only this queue-head operation performs Protobuf/COBS. No decode/re-encode
 * of an already encoded reply, and no timestamp sampled before queueing. */
int runtime_probe_encode_head(runtime_tx_slot_t *,uint64_t,uint32_t *,uint64_t *);
#endif

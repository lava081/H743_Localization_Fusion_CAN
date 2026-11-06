#ifndef GNSS_B_ROVER_INIT_H
#define GNSS_B_ROVER_INIT_H
#include <stddef.h>
#include <stdint.h>

/* Startup-only, fixed wiring: source0 is A/USART2; source1 is B/USART3,
 * connected to receiver UART1. B receiver UART2 receives A's moving RTCM.
 * Main excludes all other GNSS TX owners until active() is false. No heap,
 * blocking I/O, reset, TP5 write, arbitrary key or external command surface. */
#define GNSS_B_ROVER_KEYS 21U
#define GNSS_B_ROVER_TX_BYTES 160U
#define GNSS_B_ROVER_RESPONSE_US UINT64_C(500000)
#define GNSS_B_ROVER_TX_US UINT64_C(100000)
#define GNSS_B_ROVER_TOTAL_US UINT64_C(8000000)
enum { GNSS_B_INIT_A_READ=0,GNSS_B_INIT_B_MON=1,GNSS_B_INIT_RAM=2,
  GNSS_B_INIT_BBR=3,GNSS_B_INIT_FLASH=4,GNSS_B_INIT_WRITE=5,
  GNSS_B_INIT_SETTLE=6,GNSS_B_INIT_VERIFY_RAM=7,GNSS_B_INIT_VERIFY_BBR=8,
  GNSS_B_INIT_VERIFY_FLASH=9,GNSS_B_INIT_REBAUD=10,
  GNSS_B_INIT_RESTORE=11,GNSS_B_INIT_DONE=12,
  GNSS_B_INIT_FAILED=13,GNSS_B_INIT_STALLED=14 };
enum { GNSS_B_INIT_OK=0,GNSS_B_INIT_TIMEOUT=1,GNSS_B_INIT_NAK=2,
  GNSS_B_INIT_MALFORMED=3,GNSS_B_INIT_READBACK=4,GNSS_B_INIT_A_PROFILE=5,
  GNSS_B_INIT_TX=6,GNSS_B_INIT_BAUD=7,GNSS_B_INIT_CLOCK=8,
  GNSS_B_INIT_STREAM=9,GNSS_B_INIT_PORT=10 };
typedef int (*gnss_b_rover_send_fn)(uint8_t,const uint8_t *,size_t,void *);
/* 1=complete, 0=asynchronously pending, -1=failed. Called in main only,
 * with TX quiescent, at most once per service. Must invalidate/restart B RX. */
typedef int (*gnss_b_rover_baud_fn)(uint32_t,void *);
typedef int (*gnss_b_rover_abort_fn)(uint8_t,void *);
typedef struct {
  uint8_t state,reason,awaiting,request_state,source,attempted_38400;
  uint8_t ram_matches,bbr_matches,flash_matches,ram_verified,bbr_verified,flash_verified;
  uint8_t skipped_write,write_attempts,write_ack,write_nak,abort_requested;
  uint8_t have_epoch[2],resume_state,baud_unresolved;
  volatile uint8_t tx_active,tx_result;
  uint32_t source_epoch[2],baud,requested_baud;
  uint32_t desired[GNSS_B_ROVER_KEYS],queries,rejected,readbacks;
  uint8_t tx[GNSS_B_ROVER_TX_BYTES];uint16_t tx_length;
  uint64_t started_us,last_us,stage_us,sent_us,settle_until_us,write_sent_us;
  gnss_b_rover_send_fn send;gnss_b_rover_baud_fn rebaud;
  gnss_b_rover_abort_fn abort;void *user;
} gnss_b_rover_init_t;
_Static_assert(sizeof(gnss_b_rover_init_t)<=512U,"bounded rover commissioning RAM");
void gnss_b_rover_init(gnss_b_rover_init_t *,gnss_b_rover_send_fn,
  gnss_b_rover_baud_fn,gnss_b_rover_abort_fn,void *,uint64_t now_us);
void gnss_b_rover_service(gnss_b_rover_init_t *,uint64_t now_us);
void gnss_b_rover_observe(gnss_b_rover_init_t *,uint8_t source,uint8_t cls,
  uint8_t msg,const uint8_t *,uint16_t,uint64_t received_us,
  uint8_t receive_time_valid,uint32_t source_epoch);
/* Returns 1 iff this module owns this physical TX (including abort wait).
 * ISR publishes scalars only; zero means route completion to normal owner. */
uint8_t gnss_b_rover_tx_complete(gnss_b_rover_init_t *,uint8_t source,uint8_t ok);
uint8_t gnss_b_rover_active(const gnss_b_rover_init_t *);
/* Stalled abort keeps its immutable TX buffer and prohibits new TX owners. */
uint8_t gnss_b_rover_blocked(const gnss_b_rover_init_t *);
#endif

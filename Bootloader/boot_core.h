#ifndef H743_BOOT_CORE_H
#define H743_BOOT_CORE_H
#include "boot_protocol.h"
typedef struct {
  /* Read/program/erase callbacks only receive validated slot addresses.
   * erase gets a 128KiB-aligned sector; program always one aligned32B word. */
  int (*read)(uint32_t,void *,size_t,void *);
  int (*erase)(uint32_t,void *);
  int (*program)(uint32_t,const uint8_t[32],void *);
  void *user;
} boot_flash_ops_t;
typedef struct {
  boot_flash_ops_t flash;
  uint32_t session,next_sequence,last_sequence,last_fingerprint;
  uint32_t image_length,image_crc,offset;
  uint8_t selected,receiving,claimed,faulted,run_slot,have_last;
  boot_packet_t cached;
} boot_core_t;
void boot_core_init(boot_core_t *,const boot_flash_ops_t *,uint32_t session);
/* One complete frame, one response. No heap, retries or automatic erases.
 * Only RUN sets run_slot; COMMIT stays available for lost-ACK retries.
 * Hardware must send the RUN response through physical TC
 * before consulting run_slot and jumping. */
void boot_core_handle(boot_core_t *,const boot_packet_t *,boot_packet_t *);
/* Return a slot only for the matching latest RUN ACK physically completed. */
uint8_t boot_run_after_tc(const boot_core_t *,const boot_packet_t *,const boot_packet_t *,uint8_t ok);
int boot_image_valid(const boot_flash_ops_t *,uint8_t slot);
/* Future/stale timestamp differences cannot prematurely expire a new INFO. */
void boot_default_rejected(boot_core_t *);
int boot_default_due(const boot_core_t *,uint8_t requested,uint32_t entered,
  uint32_t last_activity,uint32_t now);
#endif

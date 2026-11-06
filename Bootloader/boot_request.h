#ifndef H743_BOOT_REQUEST_H
#define H743_BOOT_REQUEST_H
#include <stdint.h>
/* RTC backup registers0..7 hold a checked one-shot request; register8 retains
 * the reset cause and register9 the latest boot cycle-clock diagnostic.
 * No RTC calendar/clock source or backup-domain reset is used.
 * Only software-reset markers accepted; consume clears once, next reset=A. */
#if defined(__GNUC__)
__attribute__((noreturn))
#endif
void boot_request_reset(void);
uint8_t boot_request_consume(void);
void boot_request_record_diagnostic(uint32_t code);
#endif

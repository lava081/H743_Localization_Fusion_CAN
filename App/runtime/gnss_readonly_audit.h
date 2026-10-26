#ifndef GNSS_READONLY_AUDIT_H
#define GNSS_READONLY_AUDIT_H
#include <stddef.h>
#include <stdint.h>
/* Read-only UBX CFG-VALGET RAM codec. No UART, navigation writes, allocation,
 * readiness gates or retries. Caller binds receiver/source epoch and deadline.
 * Source keys: u-blox F9 HPG1.50 interface UBXDOC-963802114-12815 pp283-285,303-304; HPG1.51 pp270,276,282-283.
 * Configured rates/signals are not observed RTCM flow or common-view quality. */
#define GNSS_AUDIT_GROUPS 8U
#if GNSS_AUDIT_GROUPS > 8U
#error "audit_valid bitmap capacity exceeded"
#endif
#define GNSS_AUDIT_KEYS 6U
#define GNSS_AUDIT_QUERY_MAX 36U
#define GNSS_AUDIT_RESPONSE_MAX 46U
extern const uint32_t gnss_audit_keys[GNSS_AUDIT_GROUPS][GNSS_AUDIT_KEYS];
extern const uint8_t gnss_audit_key_counts[GNSS_AUDIT_GROUPS];
size_t gnss_audit_query(uint8_t group,uint8_t *frame,size_t capacity);
/* Payload after checksum validation by sole UBX reader. Exact keyset, RAM,
 * position0 and type width required. Failed response leaves values unchanged. */
int gnss_audit_response(uint8_t group,const uint8_t *payload,size_t length,
  uint32_t values[GNSS_AUDIT_KEYS]);
#endif

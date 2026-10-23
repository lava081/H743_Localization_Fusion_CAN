/* Canonical contract: protocol/h743/v3/h743.proto; generated, do not edit. */
#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* canonical is an INTERNAL fixed-LE adapter, never an accepted UART payload.
 * On failure no output is qualified. All source/output buffers are disjoint.
 * Per-call payload n<=742 (each kind has a smaller exact maximum), recursion<=1, no heap/callback/I/O/global scratch. */
int wire_pb_admit(uint8_t kind,const uint8_t *payload,size_t size);
int wire_pb_encode(uint8_t kind,const uint8_t *canonical,size_t size,uint8_t *payload,size_t capacity,size_t *written);
int wire_pb_decode(uint8_t kind,const uint8_t *payload,size_t size,uint8_t *canonical,size_t capacity,size_t *written);
#ifdef __cplusplus
}
#endif

#ifndef WIRE_V3_H
#define WIRE_V3_H
#include <stddef.h>
#include <stdint.h>

/* Canonical contract: main repository protocol/h743/v3/h743.proto.
 * The payload is Google Protobuf; this bounded envelope is shared by every
 * USART1 kind. Device-vendor GNSS/IMU protocols remain their native binary. */
#define WIRE_V3_VERSION 3U
#define WIRE_V3_HEADER_BYTES 30U
#define WIRE_V3_PROBE_HEADER_BYTES 22U
#define WIRE_V3_CRC_BYTES 4U
#define WIRE_V3_RAW_CAPACITY 768U
#define WIRE_V3_PAYLOAD_CAPACITY (WIRE_V3_RAW_CAPACITY-WIRE_V3_HEADER_BYTES-WIRE_V3_CRC_BYTES)
#define WIRE_V3_ENCODED_CAPACITY 774U
typedef struct {
  uint8_t kind, boot_id[16];
  uint32_t attempt_sequence;
  uint64_t clock_us;
} wire_v3_header_t;
typedef struct {
  wire_v3_header_t header;
  uint16_t payload_length;
  const uint8_t *payload; /* valid until the decoder's next input */
} wire_v3_frame_t;
typedef struct {
  uint8_t encoded[WIRE_V3_ENCODED_CAPACITY];
  uint8_t raw[WIRE_V3_RAW_CAPACITY];
  uint16_t used;
  uint8_t discarding;
  uint32_t accepted, rejected, oversize;
} wire_v3_stream_t;
size_t wire_v3_header_bytes(uint8_t kind);
uint16_t wire_v3_read_u16(const uint8_t *p);
uint32_t wire_v3_read_u32(const uint8_t *p);
uint64_t wire_v3_read_u64(const uint8_t *p);
void wire_v3_write_u16(uint8_t *p, uint16_t value);
void wire_v3_write_u32(uint8_t *p, uint32_t value);
void wire_v3_write_u64(uint8_t *p, uint64_t value);
uint32_t wire_v3_crc32c(const uint8_t *data, size_t length);
size_t wire_v3_encode(uint8_t *encoded, size_t capacity,
                      const wire_v3_header_t *header,
                      const uint8_t *payload, size_t payload_length);
int wire_v3_decode(const uint8_t *encoded, size_t encoded_length,
                    uint8_t *raw, size_t raw_capacity, wire_v3_frame_t *frame);
void wire_v3_stream_init(wire_v3_stream_t *stream);
/* Feed exactly one byte. 1=valid envelope, 0=incomplete/rejected. Kind-specific
 * Protobuf presence/domain checks follow in the typed codec, outside IRQs. */
int wire_v3_stream_feed(wire_v3_stream_t *stream, uint8_t byte, wire_v3_frame_t *frame);
int wire_v3_stream_feed_bounded(wire_v3_stream_t *,uint8_t byte,uint16_t maximum_encoded,wire_v3_frame_t *);
#endif

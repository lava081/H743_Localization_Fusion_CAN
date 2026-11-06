#ifndef H743_BOOT_PROTOCOL_H
#define H743_BOOT_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>
/* All integers little-endian; wire header is serialized, never a C struct. */
#define BOOT_WIRE_VERSION 1U
#define BOOT_LAYOUT_VERSION 1U
#define BOOT_HEADER_BYTES 20U
#define BOOT_MAX_PAYLOAD 256U
#define BOOT_MAX_FRAME (BOOT_HEADER_BYTES+BOOT_MAX_PAYLOAD+4U)
#define BOOT_DATA_BYTES 224U
#define BOOT_FLASH_BASE UINT32_C(0x08000000)
#define BOOT_FLASH_END UINT32_C(0x08200000)
#define BOOT_SECTOR_BYTES UINT32_C(0x20000)
#define BOOT_A_ORIGIN UINT32_C(0x08020000)
#define BOOT_A_BYTES UINT32_C(0x001a0000)
#define BOOT_B_ORIGIN UINT32_C(0x081c0000)
#define BOOT_B_BYTES UINT32_C(0x00040000)
#define BOOT_MANIFEST_BYTES 32U
#define BOOT_MANIFEST_MAGIC UINT32_C(0x314d3748)
enum { BOOT_INFO=1,BOOT_BEGIN=2,BOOT_DATA=3,BOOT_COMMIT=4,BOOT_RUN=5,BOOT_ABORT=6,
  BOOT_START_FAILED=0xf0,BOOT_RETRY=0xfe };
enum { BOOT_OK=0,BOOT_ERR_FRAME=1,BOOT_ERR_SESSION=2,BOOT_ERR_SEQUENCE=3,
  BOOT_ERR_SLOT=4,BOOT_ERR_LENGTH=5,BOOT_ERR_STATE=6,BOOT_ERR_RANGE=7,
  BOOT_ERR_FLASH=8,BOOT_ERR_CRC=9,BOOT_ERR_VECTOR=10,BOOT_ERR_IMAGE=11 };
typedef struct {
  uint8_t opcode,slot,status;uint32_t sequence,session;
  uint16_t length;uint8_t payload[BOOT_MAX_PAYLOAD];
} boot_packet_t;
typedef struct { uint8_t bytes[BOOT_MAX_FRAME];uint16_t used,needed; } boot_parser_t;
uint32_t boot_crc32c(const void *,size_t);
uint32_t boot_get_u32(const uint8_t *);
void boot_put_u32(uint8_t *,uint32_t);
size_t boot_packet_encode(uint8_t *,size_t,const boot_packet_t *);
/* 1=valid packet, 0=partial/resync, -1=complete frame CRC failed. */
int boot_parser_feed(boot_parser_t *,uint8_t,boot_packet_t *);
uint32_t boot_slot_origin(uint8_t);
uint32_t boot_slot_bytes(uint8_t);
int boot_vector_valid(uint32_t origin,uint32_t length,uint32_t msp,uint32_t reset);
#endif

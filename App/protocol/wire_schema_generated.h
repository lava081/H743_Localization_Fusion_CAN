/* Canonical contract: protocol/h743/v3/h743.proto; generated, do not edit. */
#ifndef WIRE_SCHEMA_GENERATED_H
#define WIRE_SCHEMA_GENERATED_H
#include "wire_v3.h"
#include <math.h>
#include <string.h>
#include <limits.h>
typedef struct { uint16_t size; uint8_t bytes[64]; } wire_blob64_t;
typedef struct { uint16_t size; uint8_t bytes[128]; } wire_blob128_t;
#include "wire_pb_codec.h"
#define WIRE_SCHEMA_SHA256 "2093eb91194ccbf70d8ef6b4f1dafe30fb12ac331da644409778f945bb403c04"
#define WIRE_PROTO_SHA256 "3ccb61a5f022b0186941502a57f4454d574f3536326e64f06a5e875f630b28ec"
_Static_assert(sizeof(float)==4 && sizeof(double)==8, "IEEE float width");
static inline int wire_schema_ascii_valid(const uint8_t *p,size_t n) {
 size_t i=0;
 while(i<n && p[i]) { if(p[i]<32 || p[i]>126)return 0; ++i; }
 if(i==0 || i==n)return 0;
 while(i<n) { if(p[i++])return 0; }
 return 1;
}
static inline void wire_schema_put_f32(uint8_t *p,float v) { uint32_t u; if(isnan(v))u=0x7fc00000U; else memcpy(&u,&v,4); wire_v3_write_u32(p,u); }
static inline void wire_schema_put_f64(uint8_t *p,double v) { uint64_t u; if(isnan(v))u=UINT64_C(0x7ff8000000000000); else memcpy(&u,&v,8); wire_v3_write_u64(p,u); }
static inline float wire_schema_get_f32(const uint8_t *p) { uint32_t u=wire_v3_read_u32(p); float v; memcpy(&v,&u,4); return v; }
static inline double wire_schema_get_f64(const uint8_t *p) { uint64_t u=wire_v3_read_u64(p); double v; memcpy(&v,&u,8); return v; }
#define WIRE_ENUM_MODE_NO_SENSORS 0U
#define WIRE_ENUM_MODE_GNSS_ONLY 1U
#define WIRE_ENUM_MODE_IMU_ONLY 2U
#define WIRE_ENUM_MODE_WHEEL_ONLY 3U
#define WIRE_ENUM_MODE_GNSS_IMU 4U
#define WIRE_ENUM_MODE_GNSS_WHEEL 5U
#define WIRE_ENUM_MODE_IMU_WHEEL 6U
#define WIRE_ENUM_MODE_FULL 7U
#define WIRE_ENUM_WHEEL_SOURCE_NONE 0U
#define WIRE_ENUM_WHEEL_SOURCE_PHYSICAL 1U
#define WIRE_ENUM_WHEEL_SOURCE_CAN 2U
#define WIRE_ENUM_HEADING_SOURCE_NONE 0U
#define WIRE_ENUM_HEADING_SOURCE_UNALIGNED 1U
#define WIRE_ENUM_HEADING_SOURCE_IMU_ALIGNED 2U
#define WIRE_ENUM_HEADING_SOURCE_DUAL_GNSS 3U
#define WIRE_ENUM_HEADING_SOURCE_DUAL_REALIGNED 4U
#define WIRE_ENUM_HEADING_SOURCE_DUAL_RECOVERING 5U
#define WIRE_ENUM_HEADING_SOURCE_COURSE_INIT 6U
#define WIRE_ENUM_HEADING_SOURCE_IMU_INITIAL 7U
#define WIRE_ENUM_HEADING_SOURCE_IMU_PROVISIONAL 8U
#define WIRE_ENUM_HEADING_SOURCE_IMU_MANUAL_COARSE 9U
#define WIRE_ENUM_RTK_STATE_NO_FIX 0U
#define WIRE_ENUM_RTK_STATE_GNSS 1U
#define WIRE_ENUM_RTK_STATE_RTK_FLOAT 2U
#define WIRE_ENUM_RTK_STATE_RTK_FIXED 3U
#define WIRE_ENUM_COORD_UNKNOWN 0U
#define WIRE_ENUM_COORD_ENU 1U
#define WIRE_ENUM_CAPTURE_MODE_UNKNOWN 0U
#define WIRE_ENUM_CAPTURE_MODE_TIM2_CH1 1U
#define WIRE_ENUM_PPS_SOURCE_UNKNOWN 0U
#define WIRE_ENUM_PPS_SOURCE_GPS_PPS 1U
#define WIRE_ENUM_TIME_EVENT_UNKNOWN 0U
#define WIRE_ENUM_TIME_EVENT_RECEIPT 1U
#define WIRE_ENUM_TIME_EVENT_STATE_EVALUATION 2U
#define WIRE_ENUM_TIME_EVENT_EXPOSURE_START_DECLARED 3U
#define WIRE_ENUM_TIME_EVENT_FRAME_END_DECLARED 4U
#define WIRE_ENUM_TIME_EVENT_LIDAR_FIRST_POINT 5U
#define WIRE_ENUM_TIME_EVENT_IMU_SAMPLE 6U
#define WIRE_ENUM_TIME_EVENT_WHEEL_INTERVAL 7U
#define WIRE_ENUM_TIME_EVENT_FSYNC_COMMAND 8U
#define WIRE_ENUM_TIME_EVENT_GNSS_EPOCH 9U
#define WIRE_ENUM_TIME_EVENT_PACKET_VALIDATED 10U
#define WIRE_ENUM_TIME_QUALITY_UNKNOWN 0U
#define WIRE_ENUM_TIME_QUALITY_ESTIMATE 1U
#define WIRE_ENUM_TIME_QUALITY_TRANSPORT_BOUND 2U
#define WIRE_ENUM_TIME_QUALITY_TOTAL_BOUND 3U
#define WIRE_ENUM_CLOCK_STATE_UNSYNCED 0U
#define WIRE_ENUM_CLOCK_STATE_ACQUIRING 1U
#define WIRE_ENUM_CLOCK_STATE_LOCKED 2U
#define WIRE_ENUM_CLOCK_STATE_HOLDOVER 3U
#define WIRE_ENUM_CLOCK_STATE_FAULT 4U
#define WIRE_ENUM_RELAY_STATE_IDLE 0U
#define WIRE_ENUM_RELAY_STATE_ASSEMBLING 1U
#define WIRE_ENUM_RELAY_STATE_UART_QUEUED 2U
#define WIRE_ENUM_RELAY_STATE_UART_SENDING 3U
#define WIRE_ENUM_RELAY_STATE_UART_COMPLETE 4U
#define WIRE_ENUM_RELAY_STATE_REJECTED 5U
#define WIRE_ENUM_RELAY_STATE_CLOSED 6U
#define WIRE_ENUM_RELAY_REASON_OK 0U
#define WIRE_ENUM_RELAY_REASON_NOT_READY 1U
#define WIRE_ENUM_RELAY_REASON_BUSY 2U
#define WIRE_ENUM_RELAY_REASON_SESSION 3U
#define WIRE_ENUM_RELAY_REASON_EPOCH 4U
#define WIRE_ENUM_RELAY_REASON_LENGTH 5U
#define WIRE_ENUM_RELAY_REASON_ORDER 6U
#define WIRE_ENUM_RELAY_REASON_EXPIRED 7U
#define WIRE_ENUM_RELAY_REASON_CRC 8U
#define WIRE_ENUM_RELAY_REASON_TX_ERROR 9U
#define WIRE_ENUM_RELAY_REASON_CLOCK 10U
#define WIRE_ENUM_RELAY_REASON_IDENTITY 11U
#define WIRE_ENUM_RELAY_REASON_DUPLICATE 12U
#define WIRE_ENUM_RELAY_REASON_TX_STALLED 13U
#define WIRE_ENUM_GNSS_ROLE_UNKNOWN 0U
#define WIRE_ENUM_GNSS_ROLE_MOVING_BASE 1U
#define WIRE_ENUM_GNSS_ROLE_ROVER 2U
#define WIRE_ENUM_GNSS_AUDIT_STATUS_UNKNOWN 0U
#define WIRE_ENUM_GNSS_AUDIT_STATUS_WAITING 1U
#define WIRE_ENUM_GNSS_AUDIT_STATUS_READBACK 2U
#define WIRE_ENUM_GNSS_AUDIT_STATUS_TIMEOUT 3U
#define WIRE_ENUM_GNSS_AUDIT_STATUS_MALFORMED 4U
#define WIRE_ENUM_GNSS_AUDIT_STATUS_TX_ERROR 5U
#define WIRE_KIND_HELLO 1U
#define WIRE_PAYLOAD_HELLO_BYTES 105U
#define WIRE_CANONICAL_HELLO_BYTES 91U
typedef struct {
 uint8_t boot_valid;
 uint8_t device_uid[12];
 char build[64];
 uint32_t uart_baud;
 uint32_t tick_hz;
 uint32_t capabilities;
 uint8_t clock_provenance;
 uint8_t init_status;
} wire_payload_hello_t;
static inline int wire_schema_valid_hello(const wire_payload_hello_t *p) {
 if(!p)return 0;
 if(p->boot_valid!=0U && p->boot_valid!=1U)return 0;
 if(!wire_schema_ascii_valid((const uint8_t*)p->build,64))return 0;
 return 1;
}
static inline size_t wire_canonical_encode_hello(uint8_t *out,size_t cap,const wire_payload_hello_t *p) {
 if(!out || cap<91U || !wire_schema_valid_hello(p))return 0;
 out[0]=p->boot_valid;
 memcpy(out+1,p->device_uid,12);
 memcpy(out+13,p->build,64);
 wire_v3_write_u32(out+77,(uint32_t)p->uart_baud);
 wire_v3_write_u32(out+81,(uint32_t)p->tick_hz);
 wire_v3_write_u32(out+85,(uint32_t)p->capabilities);
 out[89]=p->clock_provenance;
 out[90]=p->init_status;
 return 91U;
}
static inline int wire_canonical_decode_hello(const uint8_t *in,size_t n,wire_payload_hello_t *p) {
 if(!p || n!=91U || !in)return 0;
 p->boot_valid=in[0];
 memcpy(p->device_uid,in+1,12);
 memcpy(p->build,in+13,64);
 p->uart_baud=wire_v3_read_u32(in+77);
 p->tick_hz=wire_v3_read_u32(in+81);
 p->capabilities=wire_v3_read_u32(in+85);
 p->clock_provenance=in[89];
 p->init_status=in[90];
 return wire_schema_valid_hello(p);
}
static inline size_t wire_schema_encode_hello(uint8_t *out,size_t cap,const wire_payload_hello_t *p) {
 uint8_t canonical[91]; size_t result=0;
 if(!wire_schema_valid_hello(p))return 0;
 (void)wire_canonical_encode_hello(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(1,canonical,91,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_hello(const uint8_t *in,size_t n,wire_payload_hello_t *p) {
 uint8_t canonical[91]; size_t result=0;
 if(!wire_pb_decode(1,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_hello(canonical,result,p);
}
#define WIRE_KIND_LOCALIZATION 2U
#define WIRE_PAYLOAD_LOCALIZATION_BYTES 97U
#define WIRE_CANONICAL_LOCALIZATION_BYTES 64U
typedef struct {
 uint32_t ts;
 double lat;
 double lon;
 float x;
 float y;
 float alt;
 float heading;
 float speed;
 float accuracy;
 uint8_t mode;
 uint8_t valid;
 float dual_heading;
 uint8_t dual_valid;
 float fused_heading;
 uint8_t coord;
 uint8_t position_valid;
 uint8_t speed_valid;
 uint8_t wheel_valid;
 uint8_t wheel_source;
 uint8_t heading_valid;
 uint8_t fused_heading_valid;
 uint8_t absolute_position_valid;
 uint8_t rtk_status;
} wire_payload_localization_t;
static inline int wire_schema_valid_localization(const wire_payload_localization_t *p) {
 if(!p)return 0;
 if(isinf(p->lat))return 0;
 if(isinf(p->lon))return 0;
 if(isinf(p->x))return 0;
 if(isinf(p->y))return 0;
 if(isinf(p->alt))return 0;
 if(isinf(p->heading))return 0;
 if(isinf(p->speed))return 0;
 if(isinf(p->accuracy))return 0;
 if(p->mode!=0U && p->mode!=1U && p->mode!=2U && p->mode!=3U && p->mode!=4U && p->mode!=5U && p->mode!=6U && p->mode!=7U)return 0;
 if(p->valid!=0U && p->valid!=1U)return 0;
 if(isinf(p->dual_heading))return 0;
 if(p->dual_valid!=0U && p->dual_valid!=1U)return 0;
 if(isinf(p->fused_heading))return 0;
 if(p->coord!=0U && p->coord!=1U)return 0;
 if(p->position_valid!=0U && p->position_valid!=1U)return 0;
 if(p->speed_valid!=0U && p->speed_valid!=1U)return 0;
 if(p->wheel_valid!=0U && p->wheel_valid!=1U)return 0;
 if(p->wheel_source!=0U && p->wheel_source!=1U && p->wheel_source!=2U)return 0;
 if(p->heading_valid!=0U && p->heading_valid!=1U)return 0;
 if(p->fused_heading_valid!=0U && p->fused_heading_valid!=1U)return 0;
 if(p->absolute_position_valid!=0U && p->absolute_position_valid!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_localization(uint8_t *out,size_t cap,const wire_payload_localization_t *p) {
 if(!out || cap<64U || !wire_schema_valid_localization(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->ts);
 wire_schema_put_f64(out+4,p->lat);
 wire_schema_put_f64(out+12,p->lon);
 wire_schema_put_f32(out+20,p->x);
 wire_schema_put_f32(out+24,p->y);
 wire_schema_put_f32(out+28,p->alt);
 wire_schema_put_f32(out+32,p->heading);
 wire_schema_put_f32(out+36,p->speed);
 wire_schema_put_f32(out+40,p->accuracy);
 out[44]=p->mode;
 out[45]=p->valid;
 wire_schema_put_f32(out+46,p->dual_heading);
 out[50]=p->dual_valid;
 wire_schema_put_f32(out+51,p->fused_heading);
 out[55]=p->coord;
 out[56]=p->position_valid;
 out[57]=p->speed_valid;
 out[58]=p->wheel_valid;
 out[59]=p->wheel_source;
 out[60]=p->heading_valid;
 out[61]=p->fused_heading_valid;
 out[62]=p->absolute_position_valid;
 out[63]=p->rtk_status;
 return 64U;
}
static inline int wire_canonical_decode_localization(const uint8_t *in,size_t n,wire_payload_localization_t *p) {
 if(!p || n!=64U || !in)return 0;
 p->ts=wire_v3_read_u32(in+0);
 p->lat=wire_schema_get_f64(in+4);
 p->lon=wire_schema_get_f64(in+12);
 p->x=wire_schema_get_f32(in+20);
 p->y=wire_schema_get_f32(in+24);
 p->alt=wire_schema_get_f32(in+28);
 p->heading=wire_schema_get_f32(in+32);
 p->speed=wire_schema_get_f32(in+36);
 p->accuracy=wire_schema_get_f32(in+40);
 p->mode=in[44];
 p->valid=in[45];
 p->dual_heading=wire_schema_get_f32(in+46);
 p->dual_valid=in[50];
 p->fused_heading=wire_schema_get_f32(in+51);
 p->coord=in[55];
 p->position_valid=in[56];
 p->speed_valid=in[57];
 p->wheel_valid=in[58];
 p->wheel_source=in[59];
 p->heading_valid=in[60];
 p->fused_heading_valid=in[61];
 p->absolute_position_valid=in[62];
 p->rtk_status=in[63];
 return wire_schema_valid_localization(p);
}
static inline size_t wire_schema_encode_localization(uint8_t *out,size_t cap,const wire_payload_localization_t *p) {
 uint8_t canonical[64]; size_t result=0;
 if(!wire_schema_valid_localization(p))return 0;
 (void)wire_canonical_encode_localization(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(2,canonical,64,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_localization(const uint8_t *in,size_t n,wire_payload_localization_t *p) {
 uint8_t canonical[64]; size_t result=0;
 if(!wire_pb_decode(2,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_localization(canonical,result,p);
}
#define WIRE_KIND_HEADING_FUSION 3U
#define WIRE_PAYLOAD_HEADING_FUSION_BYTES 45U
#define WIRE_CANONICAL_HEADING_FUSION_BYTES 31U
typedef struct {
 uint32_t ts;
 uint32_t seq;
 float imu;
 float dual;
 uint8_t dual_valid;
 uint8_t dual_carr;
 uint32_t dual_age;
 float error;
 float fused;
 uint8_t source;
} wire_payload_heading_fusion_t;
static inline int wire_schema_valid_heading_fusion(const wire_payload_heading_fusion_t *p) {
 if(!p)return 0;
 if(isinf(p->imu))return 0;
 if(isinf(p->dual))return 0;
 if(p->dual_valid!=0U && p->dual_valid!=1U)return 0;
 if(isinf(p->error))return 0;
 if(isinf(p->fused))return 0;
 if(p->source!=0U && p->source!=1U && p->source!=2U && p->source!=3U && p->source!=4U && p->source!=5U && p->source!=6U && p->source!=7U && p->source!=8U && p->source!=9U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_heading_fusion(uint8_t *out,size_t cap,const wire_payload_heading_fusion_t *p) {
 if(!out || cap<31U || !wire_schema_valid_heading_fusion(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->ts);
 wire_v3_write_u32(out+4,(uint32_t)p->seq);
 wire_schema_put_f32(out+8,p->imu);
 wire_schema_put_f32(out+12,p->dual);
 out[16]=p->dual_valid;
 out[17]=p->dual_carr;
 wire_v3_write_u32(out+18,(uint32_t)p->dual_age);
 wire_schema_put_f32(out+22,p->error);
 wire_schema_put_f32(out+26,p->fused);
 out[30]=p->source;
 return 31U;
}
static inline int wire_canonical_decode_heading_fusion(const uint8_t *in,size_t n,wire_payload_heading_fusion_t *p) {
 if(!p || n!=31U || !in)return 0;
 p->ts=wire_v3_read_u32(in+0);
 p->seq=wire_v3_read_u32(in+4);
 p->imu=wire_schema_get_f32(in+8);
 p->dual=wire_schema_get_f32(in+12);
 p->dual_valid=in[16];
 p->dual_carr=in[17];
 p->dual_age=wire_v3_read_u32(in+18);
 p->error=wire_schema_get_f32(in+22);
 p->fused=wire_schema_get_f32(in+26);
 p->source=in[30];
 return wire_schema_valid_heading_fusion(p);
}
static inline size_t wire_schema_encode_heading_fusion(uint8_t *out,size_t cap,const wire_payload_heading_fusion_t *p) {
 uint8_t canonical[31]; size_t result=0;
 if(!wire_schema_valid_heading_fusion(p))return 0;
 (void)wire_canonical_encode_heading_fusion(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(3,canonical,31,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_heading_fusion(const uint8_t *in,size_t n,wire_payload_heading_fusion_t *p) {
 uint8_t canonical[31]; size_t result=0;
 if(!wire_pb_decode(3,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_heading_fusion(canonical,result,p);
}
#define WIRE_KIND_WHEEL 4U
#define WIRE_PAYLOAD_WHEEL_BYTES 101U
#define WIRE_CANONICAL_WHEEL_BYTES 63U
typedef struct {
 uint32_t ts;
 uint32_t seq;
 uint32_t selected_ts;
 uint32_t selected_age;
 uint8_t selected_valid;
 float FL;
 float FR;
 uint8_t FL_VALID;
 uint8_t FR_VALID;
 float PHYSICAL;
 float CAN;
 uint8_t CAN_VALID;
 float GNSS_SPEED;
 uint8_t GNSS_SPEED_VALID;
 float OUT;
 uint8_t SRC;
 uint8_t SINGLE;
 float LR_DELTA;
 float LR_RATIO;
 uint8_t LR_MISMATCH;
 float PC_DELTA;
 uint8_t PC_MISMATCH;
 uint8_t SLIP_SUSPECTED;
 uint8_t SLIP_REASON;
} wire_payload_wheel_t;
static inline int wire_schema_valid_wheel(const wire_payload_wheel_t *p) {
 if(!p)return 0;
 if(p->selected_valid!=0U && p->selected_valid!=1U)return 0;
 if(isinf(p->FL))return 0;
 if(isinf(p->FR))return 0;
 if(p->FL_VALID!=0U && p->FL_VALID!=1U)return 0;
 if(p->FR_VALID!=0U && p->FR_VALID!=1U)return 0;
 if(isinf(p->PHYSICAL))return 0;
 if(isinf(p->CAN))return 0;
 if(p->CAN_VALID!=0U && p->CAN_VALID!=1U)return 0;
 if(isinf(p->GNSS_SPEED))return 0;
 if(p->GNSS_SPEED_VALID!=0U && p->GNSS_SPEED_VALID!=1U)return 0;
 if(isinf(p->OUT))return 0;
 if(p->SRC!=0U && p->SRC!=1U && p->SRC!=2U)return 0;
 if(p->SINGLE!=0U && p->SINGLE!=1U)return 0;
 if(isinf(p->LR_DELTA))return 0;
 if(isinf(p->LR_RATIO))return 0;
 if(p->LR_MISMATCH!=0U && p->LR_MISMATCH!=1U)return 0;
 if(isinf(p->PC_DELTA))return 0;
 if(p->PC_MISMATCH!=0U && p->PC_MISMATCH!=1U)return 0;
 if(p->SLIP_SUSPECTED!=0U && p->SLIP_SUSPECTED!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_wheel(uint8_t *out,size_t cap,const wire_payload_wheel_t *p) {
 if(!out || cap<63U || !wire_schema_valid_wheel(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->ts);
 wire_v3_write_u32(out+4,(uint32_t)p->seq);
 wire_v3_write_u32(out+8,(uint32_t)p->selected_ts);
 wire_v3_write_u32(out+12,(uint32_t)p->selected_age);
 out[16]=p->selected_valid;
 wire_schema_put_f32(out+17,p->FL);
 wire_schema_put_f32(out+21,p->FR);
 out[25]=p->FL_VALID;
 out[26]=p->FR_VALID;
 wire_schema_put_f32(out+27,p->PHYSICAL);
 wire_schema_put_f32(out+31,p->CAN);
 out[35]=p->CAN_VALID;
 wire_schema_put_f32(out+36,p->GNSS_SPEED);
 out[40]=p->GNSS_SPEED_VALID;
 wire_schema_put_f32(out+41,p->OUT);
 out[45]=p->SRC;
 out[46]=p->SINGLE;
 wire_schema_put_f32(out+47,p->LR_DELTA);
 wire_schema_put_f32(out+51,p->LR_RATIO);
 out[55]=p->LR_MISMATCH;
 wire_schema_put_f32(out+56,p->PC_DELTA);
 out[60]=p->PC_MISMATCH;
 out[61]=p->SLIP_SUSPECTED;
 out[62]=p->SLIP_REASON;
 return 63U;
}
static inline int wire_canonical_decode_wheel(const uint8_t *in,size_t n,wire_payload_wheel_t *p) {
 if(!p || n!=63U || !in)return 0;
 p->ts=wire_v3_read_u32(in+0);
 p->seq=wire_v3_read_u32(in+4);
 p->selected_ts=wire_v3_read_u32(in+8);
 p->selected_age=wire_v3_read_u32(in+12);
 p->selected_valid=in[16];
 p->FL=wire_schema_get_f32(in+17);
 p->FR=wire_schema_get_f32(in+21);
 p->FL_VALID=in[25];
 p->FR_VALID=in[26];
 p->PHYSICAL=wire_schema_get_f32(in+27);
 p->CAN=wire_schema_get_f32(in+31);
 p->CAN_VALID=in[35];
 p->GNSS_SPEED=wire_schema_get_f32(in+36);
 p->GNSS_SPEED_VALID=in[40];
 p->OUT=wire_schema_get_f32(in+41);
 p->SRC=in[45];
 p->SINGLE=in[46];
 p->LR_DELTA=wire_schema_get_f32(in+47);
 p->LR_RATIO=wire_schema_get_f32(in+51);
 p->LR_MISMATCH=in[55];
 p->PC_DELTA=wire_schema_get_f32(in+56);
 p->PC_MISMATCH=in[60];
 p->SLIP_SUSPECTED=in[61];
 p->SLIP_REASON=in[62];
 return wire_schema_valid_wheel(p);
}
static inline size_t wire_schema_encode_wheel(uint8_t *out,size_t cap,const wire_payload_wheel_t *p) {
 uint8_t canonical[63]; size_t result=0;
 if(!wire_schema_valid_wheel(p))return 0;
 (void)wire_canonical_encode_wheel(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(4,canonical,63,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_wheel(const uint8_t *in,size_t n,wire_payload_wheel_t *p) {
 uint8_t canonical[63]; size_t result=0;
 if(!wire_pb_decode(4,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_wheel(canonical,result,p);
}
#define WIRE_KIND_NAV_DIAG 5U
#define WIRE_PAYLOAD_NAV_DIAG_BYTES 243U
#define WIRE_CANONICAL_NAV_DIAG_BYTES 134U
typedef struct {
 uint32_t ts;
 uint8_t source;
 uint8_t dr;
 uint8_t continuous;
 uint8_t aligned;
 uint8_t alignment_source;
 uint8_t estimate_flags;
 uint8_t heading_reliable;
 uint8_t accuracy_current;
 uint8_t stationary;
 uint8_t static_hold;
 uint8_t static_degraded;
 uint8_t drift_reject;
 uint8_t origin_valid;
 double origin_lat;
 double origin_lon;
 uint32_t dr_age;
 uint32_t aiding_age;
 float dr_distance;
 uint8_t limit;
 uint8_t recovery;
 uint32_t gnss_reject;
 uint32_t heading_reject;
 uint32_t time_gap;
 uint32_t reanchors;
 uint32_t debug_mask;
 uint32_t imu_age;
 uint32_t gnss_a_age;
 uint32_t gnss_b_age;
 uint32_t wheel_age;
 float gnss_hacc_limit;
 uint8_t fusion_policy;
 uint8_t aid_level;
 uint8_t aid_target;
 uint32_t aid_interval;
 uint32_t corrections;
 uint32_t imu_reject;
 uint8_t static_yaw_hold;
 uint8_t wheel_slip;
 uint8_t wheel_dir_fault;
 uint32_t imu_raw_age;
 uint32_t imu_crc;
 uint32_t imu_timeout;
 uint32_t heading_aid_age;
 uint8_t heading_recovery;
 float dual_acc;
 float imu_yaw_bias;
 float manual_yaw_err;
} wire_payload_nav_diag_t;
static inline int wire_schema_valid_nav_diag(const wire_payload_nav_diag_t *p) {
 if(!p)return 0;
 if(p->dr!=0U && p->dr!=1U)return 0;
 if(p->continuous!=0U && p->continuous!=1U)return 0;
 if(p->aligned!=0U && p->aligned!=1U)return 0;
 if(p->heading_reliable!=0U && p->heading_reliable!=1U)return 0;
 if(p->accuracy_current!=0U && p->accuracy_current!=1U)return 0;
 if(p->stationary!=0U && p->stationary!=1U)return 0;
 if(p->static_hold!=0U && p->static_hold!=1U)return 0;
 if(p->static_degraded!=0U && p->static_degraded!=1U)return 0;
 if(p->origin_valid!=0U && p->origin_valid!=1U)return 0;
 if(isinf(p->origin_lat))return 0;
 if(isinf(p->origin_lon))return 0;
 if(isinf(p->dr_distance))return 0;
 if(p->limit!=0U && p->limit!=1U)return 0;
 if(isinf(p->gnss_hacc_limit))return 0;
 if(p->static_yaw_hold!=0U && p->static_yaw_hold!=1U)return 0;
 if(p->wheel_slip!=0U && p->wheel_slip!=1U)return 0;
 if(p->wheel_dir_fault!=0U && p->wheel_dir_fault!=1U)return 0;
 if(isinf(p->dual_acc))return 0;
 if(isinf(p->imu_yaw_bias))return 0;
 if(isinf(p->manual_yaw_err))return 0;
 return 1;
}
static inline size_t wire_canonical_encode_nav_diag(uint8_t *out,size_t cap,const wire_payload_nav_diag_t *p) {
 if(!out || cap<134U || !wire_schema_valid_nav_diag(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->ts);
 out[4]=p->source;
 out[5]=p->dr;
 out[6]=p->continuous;
 out[7]=p->aligned;
 out[8]=p->alignment_source;
 out[9]=p->estimate_flags;
 out[10]=p->heading_reliable;
 out[11]=p->accuracy_current;
 out[12]=p->stationary;
 out[13]=p->static_hold;
 out[14]=p->static_degraded;
 out[15]=p->drift_reject;
 out[16]=p->origin_valid;
 wire_schema_put_f64(out+17,p->origin_lat);
 wire_schema_put_f64(out+25,p->origin_lon);
 wire_v3_write_u32(out+33,(uint32_t)p->dr_age);
 wire_v3_write_u32(out+37,(uint32_t)p->aiding_age);
 wire_schema_put_f32(out+41,p->dr_distance);
 out[45]=p->limit;
 out[46]=p->recovery;
 wire_v3_write_u32(out+47,(uint32_t)p->gnss_reject);
 wire_v3_write_u32(out+51,(uint32_t)p->heading_reject);
 wire_v3_write_u32(out+55,(uint32_t)p->time_gap);
 wire_v3_write_u32(out+59,(uint32_t)p->reanchors);
 wire_v3_write_u32(out+63,(uint32_t)p->debug_mask);
 wire_v3_write_u32(out+67,(uint32_t)p->imu_age);
 wire_v3_write_u32(out+71,(uint32_t)p->gnss_a_age);
 wire_v3_write_u32(out+75,(uint32_t)p->gnss_b_age);
 wire_v3_write_u32(out+79,(uint32_t)p->wheel_age);
 wire_schema_put_f32(out+83,p->gnss_hacc_limit);
 out[87]=p->fusion_policy;
 out[88]=p->aid_level;
 out[89]=p->aid_target;
 wire_v3_write_u32(out+90,(uint32_t)p->aid_interval);
 wire_v3_write_u32(out+94,(uint32_t)p->corrections);
 wire_v3_write_u32(out+98,(uint32_t)p->imu_reject);
 out[102]=p->static_yaw_hold;
 out[103]=p->wheel_slip;
 out[104]=p->wheel_dir_fault;
 wire_v3_write_u32(out+105,(uint32_t)p->imu_raw_age);
 wire_v3_write_u32(out+109,(uint32_t)p->imu_crc);
 wire_v3_write_u32(out+113,(uint32_t)p->imu_timeout);
 wire_v3_write_u32(out+117,(uint32_t)p->heading_aid_age);
 out[121]=p->heading_recovery;
 wire_schema_put_f32(out+122,p->dual_acc);
 wire_schema_put_f32(out+126,p->imu_yaw_bias);
 wire_schema_put_f32(out+130,p->manual_yaw_err);
 return 134U;
}
static inline int wire_canonical_decode_nav_diag(const uint8_t *in,size_t n,wire_payload_nav_diag_t *p) {
 if(!p || n!=134U || !in)return 0;
 p->ts=wire_v3_read_u32(in+0);
 p->source=in[4];
 p->dr=in[5];
 p->continuous=in[6];
 p->aligned=in[7];
 p->alignment_source=in[8];
 p->estimate_flags=in[9];
 p->heading_reliable=in[10];
 p->accuracy_current=in[11];
 p->stationary=in[12];
 p->static_hold=in[13];
 p->static_degraded=in[14];
 p->drift_reject=in[15];
 p->origin_valid=in[16];
 p->origin_lat=wire_schema_get_f64(in+17);
 p->origin_lon=wire_schema_get_f64(in+25);
 p->dr_age=wire_v3_read_u32(in+33);
 p->aiding_age=wire_v3_read_u32(in+37);
 p->dr_distance=wire_schema_get_f32(in+41);
 p->limit=in[45];
 p->recovery=in[46];
 p->gnss_reject=wire_v3_read_u32(in+47);
 p->heading_reject=wire_v3_read_u32(in+51);
 p->time_gap=wire_v3_read_u32(in+55);
 p->reanchors=wire_v3_read_u32(in+59);
 p->debug_mask=wire_v3_read_u32(in+63);
 p->imu_age=wire_v3_read_u32(in+67);
 p->gnss_a_age=wire_v3_read_u32(in+71);
 p->gnss_b_age=wire_v3_read_u32(in+75);
 p->wheel_age=wire_v3_read_u32(in+79);
 p->gnss_hacc_limit=wire_schema_get_f32(in+83);
 p->fusion_policy=in[87];
 p->aid_level=in[88];
 p->aid_target=in[89];
 p->aid_interval=wire_v3_read_u32(in+90);
 p->corrections=wire_v3_read_u32(in+94);
 p->imu_reject=wire_v3_read_u32(in+98);
 p->static_yaw_hold=in[102];
 p->wheel_slip=in[103];
 p->wheel_dir_fault=in[104];
 p->imu_raw_age=wire_v3_read_u32(in+105);
 p->imu_crc=wire_v3_read_u32(in+109);
 p->imu_timeout=wire_v3_read_u32(in+113);
 p->heading_aid_age=wire_v3_read_u32(in+117);
 p->heading_recovery=in[121];
 p->dual_acc=wire_schema_get_f32(in+122);
 p->imu_yaw_bias=wire_schema_get_f32(in+126);
 p->manual_yaw_err=wire_schema_get_f32(in+130);
 return wire_schema_valid_nav_diag(p);
}
static inline size_t wire_schema_encode_nav_diag(uint8_t *out,size_t cap,const wire_payload_nav_diag_t *p) {
 uint8_t canonical[134]; size_t result=0;
 if(!wire_schema_valid_nav_diag(p))return 0;
 (void)wire_canonical_encode_nav_diag(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(5,canonical,134,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_nav_diag(const uint8_t *in,size_t n,wire_payload_nav_diag_t *p) {
 uint8_t canonical[134]; size_t result=0;
 if(!wire_pb_decode(5,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_nav_diag(canonical,result,p);
}
#define WIRE_KIND_RUNTIME_DIAG 6U
#define WIRE_PAYLOAD_RUNTIME_DIAG_BYTES 177U
#define WIRE_CANONICAL_RUNTIME_DIAG_BYTES 134U
typedef struct {
 uint32_t ts;
 uint8_t protocol;
 char build[64];
 uint32_t tx_ok;
 uint32_t tx_full;
 uint32_t tx_stale;
 uint32_t tx_rate;
 uint32_t tx_invalid;
 uint32_t tx_error;
 uint32_t tx_age_max;
 uint32_t fusion_skip;
 uint32_t wheel_skip;
 uint32_t loc_skip;
 uint32_t report_skip;
 uint32_t rx_budget;
 uint32_t rx_overrun;
 uint32_t loop_us_max;
 uint32_t fusion_us_max;
 uint32_t dwt_invalid;
 uint8_t debug_build;
} wire_payload_runtime_diag_t;
static inline int wire_schema_valid_runtime_diag(const wire_payload_runtime_diag_t *p) {
 if(!p)return 0;
 if(!wire_schema_ascii_valid((const uint8_t*)p->build,64))return 0;
 if(p->debug_build!=0U && p->debug_build!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_runtime_diag(uint8_t *out,size_t cap,const wire_payload_runtime_diag_t *p) {
 if(!out || cap<134U || !wire_schema_valid_runtime_diag(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->ts);
 out[4]=p->protocol;
 memcpy(out+5,p->build,64);
 wire_v3_write_u32(out+69,(uint32_t)p->tx_ok);
 wire_v3_write_u32(out+73,(uint32_t)p->tx_full);
 wire_v3_write_u32(out+77,(uint32_t)p->tx_stale);
 wire_v3_write_u32(out+81,(uint32_t)p->tx_rate);
 wire_v3_write_u32(out+85,(uint32_t)p->tx_invalid);
 wire_v3_write_u32(out+89,(uint32_t)p->tx_error);
 wire_v3_write_u32(out+93,(uint32_t)p->tx_age_max);
 wire_v3_write_u32(out+97,(uint32_t)p->fusion_skip);
 wire_v3_write_u32(out+101,(uint32_t)p->wheel_skip);
 wire_v3_write_u32(out+105,(uint32_t)p->loc_skip);
 wire_v3_write_u32(out+109,(uint32_t)p->report_skip);
 wire_v3_write_u32(out+113,(uint32_t)p->rx_budget);
 wire_v3_write_u32(out+117,(uint32_t)p->rx_overrun);
 wire_v3_write_u32(out+121,(uint32_t)p->loop_us_max);
 wire_v3_write_u32(out+125,(uint32_t)p->fusion_us_max);
 wire_v3_write_u32(out+129,(uint32_t)p->dwt_invalid);
 out[133]=p->debug_build;
 return 134U;
}
static inline int wire_canonical_decode_runtime_diag(const uint8_t *in,size_t n,wire_payload_runtime_diag_t *p) {
 if(!p || n!=134U || !in)return 0;
 p->ts=wire_v3_read_u32(in+0);
 p->protocol=in[4];
 memcpy(p->build,in+5,64);
 p->tx_ok=wire_v3_read_u32(in+69);
 p->tx_full=wire_v3_read_u32(in+73);
 p->tx_stale=wire_v3_read_u32(in+77);
 p->tx_rate=wire_v3_read_u32(in+81);
 p->tx_invalid=wire_v3_read_u32(in+85);
 p->tx_error=wire_v3_read_u32(in+89);
 p->tx_age_max=wire_v3_read_u32(in+93);
 p->fusion_skip=wire_v3_read_u32(in+97);
 p->wheel_skip=wire_v3_read_u32(in+101);
 p->loc_skip=wire_v3_read_u32(in+105);
 p->report_skip=wire_v3_read_u32(in+109);
 p->rx_budget=wire_v3_read_u32(in+113);
 p->rx_overrun=wire_v3_read_u32(in+117);
 p->loop_us_max=wire_v3_read_u32(in+121);
 p->fusion_us_max=wire_v3_read_u32(in+125);
 p->dwt_invalid=wire_v3_read_u32(in+129);
 p->debug_build=in[133];
 return wire_schema_valid_runtime_diag(p);
}
static inline size_t wire_schema_encode_runtime_diag(uint8_t *out,size_t cap,const wire_payload_runtime_diag_t *p) {
 uint8_t canonical[134]; size_t result=0;
 if(!wire_schema_valid_runtime_diag(p))return 0;
 (void)wire_canonical_encode_runtime_diag(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(6,canonical,134,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_runtime_diag(const uint8_t *in,size_t n,wire_payload_runtime_diag_t *p) {
 uint8_t canonical[134]; size_t result=0;
 if(!wire_pb_decode(6,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_runtime_diag(canonical,result,p);
}
#define WIRE_KIND_F9P_DIAG 7U
#define WIRE_PAYLOAD_F9P_DIAG_BYTES 89U
#define WIRE_CANONICAL_F9P_DIAG_BYTES 58U
typedef struct {
 uint32_t A_BYTES;
 uint32_t A_PVT;
 uint32_t A_ERR;
 uint32_t A_RESTART;
 uint32_t A_AGE;
 uint32_t A_PVT_AGE;
 uint32_t B_BYTES;
 uint32_t B_PVT;
 uint32_t B_ERR;
 uint32_t B_RESTART;
 uint32_t B_AGE;
 uint32_t B_PVT_AGE;
 float A_HACC;
 float B_HACC;
 uint8_t A_SV;
 uint8_t B_SV;
} wire_payload_f9p_diag_t;
static inline int wire_schema_valid_f9p_diag(const wire_payload_f9p_diag_t *p) {
 if(!p)return 0;
 if(isinf(p->A_HACC))return 0;
 if(isinf(p->B_HACC))return 0;
 return 1;
}
static inline size_t wire_canonical_encode_f9p_diag(uint8_t *out,size_t cap,const wire_payload_f9p_diag_t *p) {
 if(!out || cap<58U || !wire_schema_valid_f9p_diag(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->A_BYTES);
 wire_v3_write_u32(out+4,(uint32_t)p->A_PVT);
 wire_v3_write_u32(out+8,(uint32_t)p->A_ERR);
 wire_v3_write_u32(out+12,(uint32_t)p->A_RESTART);
 wire_v3_write_u32(out+16,(uint32_t)p->A_AGE);
 wire_v3_write_u32(out+20,(uint32_t)p->A_PVT_AGE);
 wire_v3_write_u32(out+24,(uint32_t)p->B_BYTES);
 wire_v3_write_u32(out+28,(uint32_t)p->B_PVT);
 wire_v3_write_u32(out+32,(uint32_t)p->B_ERR);
 wire_v3_write_u32(out+36,(uint32_t)p->B_RESTART);
 wire_v3_write_u32(out+40,(uint32_t)p->B_AGE);
 wire_v3_write_u32(out+44,(uint32_t)p->B_PVT_AGE);
 wire_schema_put_f32(out+48,p->A_HACC);
 wire_schema_put_f32(out+52,p->B_HACC);
 out[56]=p->A_SV;
 out[57]=p->B_SV;
 return 58U;
}
static inline int wire_canonical_decode_f9p_diag(const uint8_t *in,size_t n,wire_payload_f9p_diag_t *p) {
 if(!p || n!=58U || !in)return 0;
 p->A_BYTES=wire_v3_read_u32(in+0);
 p->A_PVT=wire_v3_read_u32(in+4);
 p->A_ERR=wire_v3_read_u32(in+8);
 p->A_RESTART=wire_v3_read_u32(in+12);
 p->A_AGE=wire_v3_read_u32(in+16);
 p->A_PVT_AGE=wire_v3_read_u32(in+20);
 p->B_BYTES=wire_v3_read_u32(in+24);
 p->B_PVT=wire_v3_read_u32(in+28);
 p->B_ERR=wire_v3_read_u32(in+32);
 p->B_RESTART=wire_v3_read_u32(in+36);
 p->B_AGE=wire_v3_read_u32(in+40);
 p->B_PVT_AGE=wire_v3_read_u32(in+44);
 p->A_HACC=wire_schema_get_f32(in+48);
 p->B_HACC=wire_schema_get_f32(in+52);
 p->A_SV=in[56];
 p->B_SV=in[57];
 return wire_schema_valid_f9p_diag(p);
}
static inline size_t wire_schema_encode_f9p_diag(uint8_t *out,size_t cap,const wire_payload_f9p_diag_t *p) {
 uint8_t canonical[58]; size_t result=0;
 if(!wire_schema_valid_f9p_diag(p))return 0;
 (void)wire_canonical_encode_f9p_diag(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(7,canonical,58,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_f9p_diag(const uint8_t *in,size_t n,wire_payload_f9p_diag_t *p) {
 uint8_t canonical[58]; size_t result=0;
 if(!wire_pb_decode(7,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_f9p_diag(canonical,result,p);
}
#define WIRE_KIND_RTK_DIAG 8U
#define WIRE_PAYLOAD_RTK_DIAG_BYTES 48U
#define WIRE_CANONICAL_RTK_DIAG_BYTES 26U
typedef struct {
 uint32_t A_pvt;
 uint8_t A_fix;
 uint8_t A_ok;
 uint8_t A_diff;
 uint8_t A_carr;
 uint8_t A_state;
 uint32_t A_age;
 uint32_t B_pvt;
 uint8_t B_fix;
 uint8_t B_ok;
 uint8_t B_diff;
 uint8_t B_carr;
 uint8_t B_state;
 uint32_t B_age;
} wire_payload_rtk_diag_t;
static inline int wire_schema_valid_rtk_diag(const wire_payload_rtk_diag_t *p) {
 if(!p)return 0;
 if(p->A_ok!=0U && p->A_ok!=1U)return 0;
 if(p->A_diff!=0U && p->A_diff!=1U)return 0;
 if(p->A_state!=0U && p->A_state!=1U && p->A_state!=2U && p->A_state!=3U)return 0;
 if(p->B_ok!=0U && p->B_ok!=1U)return 0;
 if(p->B_diff!=0U && p->B_diff!=1U)return 0;
 if(p->B_state!=0U && p->B_state!=1U && p->B_state!=2U && p->B_state!=3U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_rtk_diag(uint8_t *out,size_t cap,const wire_payload_rtk_diag_t *p) {
 if(!out || cap<26U || !wire_schema_valid_rtk_diag(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->A_pvt);
 out[4]=p->A_fix;
 out[5]=p->A_ok;
 out[6]=p->A_diff;
 out[7]=p->A_carr;
 out[8]=p->A_state;
 wire_v3_write_u32(out+9,(uint32_t)p->A_age);
 wire_v3_write_u32(out+13,(uint32_t)p->B_pvt);
 out[17]=p->B_fix;
 out[18]=p->B_ok;
 out[19]=p->B_diff;
 out[20]=p->B_carr;
 out[21]=p->B_state;
 wire_v3_write_u32(out+22,(uint32_t)p->B_age);
 return 26U;
}
static inline int wire_canonical_decode_rtk_diag(const uint8_t *in,size_t n,wire_payload_rtk_diag_t *p) {
 if(!p || n!=26U || !in)return 0;
 p->A_pvt=wire_v3_read_u32(in+0);
 p->A_fix=in[4];
 p->A_ok=in[5];
 p->A_diff=in[6];
 p->A_carr=in[7];
 p->A_state=in[8];
 p->A_age=wire_v3_read_u32(in+9);
 p->B_pvt=wire_v3_read_u32(in+13);
 p->B_fix=in[17];
 p->B_ok=in[18];
 p->B_diff=in[19];
 p->B_carr=in[20];
 p->B_state=in[21];
 p->B_age=wire_v3_read_u32(in+22);
 return wire_schema_valid_rtk_diag(p);
}
static inline size_t wire_schema_encode_rtk_diag(uint8_t *out,size_t cap,const wire_payload_rtk_diag_t *p) {
 uint8_t canonical[26]; size_t result=0;
 if(!wire_schema_valid_rtk_diag(p))return 0;
 (void)wire_canonical_encode_rtk_diag(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(8,canonical,26,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_rtk_diag(const uint8_t *in,size_t n,wire_payload_rtk_diag_t *p) {
 uint8_t canonical[26]; size_t result=0;
 if(!wire_pb_decode(8,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_rtk_diag(canonical,result,p);
}
#define WIRE_KIND_DUAL_GNSS 9U
#define WIRE_PAYLOAD_DUAL_GNSS_BYTES 103U
#define WIRE_CANONICAL_DUAL_GNSS_BYTES 62U
typedef struct {
 uint32_t count;
 uint32_t valid_count;
 uint8_t current_rel_valid;
 uint8_t current_heading_valid;
 uint8_t current_is_moving;
 uint8_t current_carr;
 uint32_t baseline_mm;
 int32_t rel_heading_1e5deg;
 int32_t vehicle_heading_1e5deg;
 uint8_t last_valid_carr;
 uint32_t age_ms;
 uint8_t fresh;
 uint32_t raw_count;
 uint32_t raw_flags;
 uint32_t raw_baseline_mm;
 int32_t raw_rel_heading_1e5deg;
 uint32_t raw_acc_heading_1e5deg;
 uint32_t raw_itow_ms;
 uint32_t raw_age_ms;
 uint32_t reject_reason;
} wire_payload_dual_gnss_t;
static inline int wire_schema_valid_dual_gnss(const wire_payload_dual_gnss_t *p) {
 if(!p)return 0;
 if(p->current_rel_valid!=0U && p->current_rel_valid!=1U)return 0;
 if(p->current_heading_valid!=0U && p->current_heading_valid!=1U)return 0;
 if(p->current_is_moving!=0U && p->current_is_moving!=1U)return 0;
 if(p->fresh!=0U && p->fresh!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_dual_gnss(uint8_t *out,size_t cap,const wire_payload_dual_gnss_t *p) {
 if(!out || cap<62U || !wire_schema_valid_dual_gnss(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->count);
 wire_v3_write_u32(out+4,(uint32_t)p->valid_count);
 out[8]=p->current_rel_valid;
 out[9]=p->current_heading_valid;
 out[10]=p->current_is_moving;
 out[11]=p->current_carr;
 wire_v3_write_u32(out+12,(uint32_t)p->baseline_mm);
 wire_v3_write_u32(out+16,(uint32_t)p->rel_heading_1e5deg);
 wire_v3_write_u32(out+20,(uint32_t)p->vehicle_heading_1e5deg);
 out[24]=p->last_valid_carr;
 wire_v3_write_u32(out+25,(uint32_t)p->age_ms);
 out[29]=p->fresh;
 wire_v3_write_u32(out+30,(uint32_t)p->raw_count);
 wire_v3_write_u32(out+34,(uint32_t)p->raw_flags);
 wire_v3_write_u32(out+38,(uint32_t)p->raw_baseline_mm);
 wire_v3_write_u32(out+42,(uint32_t)p->raw_rel_heading_1e5deg);
 wire_v3_write_u32(out+46,(uint32_t)p->raw_acc_heading_1e5deg);
 wire_v3_write_u32(out+50,(uint32_t)p->raw_itow_ms);
 wire_v3_write_u32(out+54,(uint32_t)p->raw_age_ms);
 wire_v3_write_u32(out+58,(uint32_t)p->reject_reason);
 return 62U;
}
static inline int wire_canonical_decode_dual_gnss(const uint8_t *in,size_t n,wire_payload_dual_gnss_t *p) {
 if(!p || n!=62U || !in)return 0;
 p->count=wire_v3_read_u32(in+0);
 p->valid_count=wire_v3_read_u32(in+4);
 p->current_rel_valid=in[8];
 p->current_heading_valid=in[9];
 p->current_is_moving=in[10];
 p->current_carr=in[11];
 p->baseline_mm=wire_v3_read_u32(in+12);
 { uint32_t u=wire_v3_read_u32(in+16); memcpy(&p->rel_heading_1e5deg,&u,4); }
 { uint32_t u=wire_v3_read_u32(in+20); memcpy(&p->vehicle_heading_1e5deg,&u,4); }
 p->last_valid_carr=in[24];
 p->age_ms=wire_v3_read_u32(in+25);
 p->fresh=in[29];
 p->raw_count=wire_v3_read_u32(in+30);
 p->raw_flags=wire_v3_read_u32(in+34);
 p->raw_baseline_mm=wire_v3_read_u32(in+38);
 { uint32_t u=wire_v3_read_u32(in+42); memcpy(&p->raw_rel_heading_1e5deg,&u,4); }
 p->raw_acc_heading_1e5deg=wire_v3_read_u32(in+46);
 p->raw_itow_ms=wire_v3_read_u32(in+50);
 p->raw_age_ms=wire_v3_read_u32(in+54);
 p->reject_reason=wire_v3_read_u32(in+58);
 return wire_schema_valid_dual_gnss(p);
}
static inline size_t wire_schema_encode_dual_gnss(uint8_t *out,size_t cap,const wire_payload_dual_gnss_t *p) {
 uint8_t canonical[62]; size_t result=0;
 if(!wire_schema_valid_dual_gnss(p))return 0;
 (void)wire_canonical_encode_dual_gnss(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(9,canonical,62,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_dual_gnss(const uint8_t *in,size_t n,wire_payload_dual_gnss_t *p) {
 uint8_t canonical[62]; size_t result=0;
 if(!wire_pb_decode(9,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_dual_gnss(canonical,result,p);
}
#define WIRE_KIND_TIME_DIAG 10U
#define WIRE_PAYLOAD_TIME_DIAG_BYTES 101U
#define WIRE_CANONICAL_TIME_DIAG_BYTES 60U
typedef struct {
 uint32_t ts;
 uint32_t pps_count;
 uint32_t pps_tick_ms;
 uint32_t pps_age_ms;
 uint32_t period_ms;
 uint8_t period_valid;
 uint8_t capture_mode;
 uint8_t source;
 uint8_t utc_valid;
 uint8_t protocol;
 uint32_t pps_capture_us;
 uint32_t timer_hz;
 uint32_t timer_now_us;
 uint32_t period_us;
 uint8_t pps_seen;
 uint8_t pps_fresh;
 uint32_t overcapture;
 uint32_t period_reject;
 uint8_t timer_ready;
 uint32_t init_count;
 uint32_t pps_irq_delay_us;
} wire_payload_time_diag_t;
static inline int wire_schema_valid_time_diag(const wire_payload_time_diag_t *p) {
 if(!p)return 0;
 if(p->period_valid!=0U && p->period_valid!=1U)return 0;
 if(p->capture_mode!=0U && p->capture_mode!=1U)return 0;
 if(p->source!=0U && p->source!=1U)return 0;
 if(p->utc_valid!=0U && p->utc_valid!=1U)return 0;
 if(p->pps_seen!=0U && p->pps_seen!=1U)return 0;
 if(p->pps_fresh!=0U && p->pps_fresh!=1U)return 0;
 if(p->timer_ready!=0U && p->timer_ready!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_time_diag(uint8_t *out,size_t cap,const wire_payload_time_diag_t *p) {
 if(!out || cap<60U || !wire_schema_valid_time_diag(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->ts);
 wire_v3_write_u32(out+4,(uint32_t)p->pps_count);
 wire_v3_write_u32(out+8,(uint32_t)p->pps_tick_ms);
 wire_v3_write_u32(out+12,(uint32_t)p->pps_age_ms);
 wire_v3_write_u32(out+16,(uint32_t)p->period_ms);
 out[20]=p->period_valid;
 out[21]=p->capture_mode;
 out[22]=p->source;
 out[23]=p->utc_valid;
 out[24]=p->protocol;
 wire_v3_write_u32(out+25,(uint32_t)p->pps_capture_us);
 wire_v3_write_u32(out+29,(uint32_t)p->timer_hz);
 wire_v3_write_u32(out+33,(uint32_t)p->timer_now_us);
 wire_v3_write_u32(out+37,(uint32_t)p->period_us);
 out[41]=p->pps_seen;
 out[42]=p->pps_fresh;
 wire_v3_write_u32(out+43,(uint32_t)p->overcapture);
 wire_v3_write_u32(out+47,(uint32_t)p->period_reject);
 out[51]=p->timer_ready;
 wire_v3_write_u32(out+52,(uint32_t)p->init_count);
 wire_v3_write_u32(out+56,(uint32_t)p->pps_irq_delay_us);
 return 60U;
}
static inline int wire_canonical_decode_time_diag(const uint8_t *in,size_t n,wire_payload_time_diag_t *p) {
 if(!p || n!=60U || !in)return 0;
 p->ts=wire_v3_read_u32(in+0);
 p->pps_count=wire_v3_read_u32(in+4);
 p->pps_tick_ms=wire_v3_read_u32(in+8);
 p->pps_age_ms=wire_v3_read_u32(in+12);
 p->period_ms=wire_v3_read_u32(in+16);
 p->period_valid=in[20];
 p->capture_mode=in[21];
 p->source=in[22];
 p->utc_valid=in[23];
 p->protocol=in[24];
 p->pps_capture_us=wire_v3_read_u32(in+25);
 p->timer_hz=wire_v3_read_u32(in+29);
 p->timer_now_us=wire_v3_read_u32(in+33);
 p->period_us=wire_v3_read_u32(in+37);
 p->pps_seen=in[41];
 p->pps_fresh=in[42];
 p->overcapture=wire_v3_read_u32(in+43);
 p->period_reject=wire_v3_read_u32(in+47);
 p->timer_ready=in[51];
 p->init_count=wire_v3_read_u32(in+52);
 p->pps_irq_delay_us=wire_v3_read_u32(in+56);
 return wire_schema_valid_time_diag(p);
}
static inline size_t wire_schema_encode_time_diag(uint8_t *out,size_t cap,const wire_payload_time_diag_t *p) {
 uint8_t canonical[60]; size_t result=0;
 if(!wire_schema_valid_time_diag(p))return 0;
 (void)wire_canonical_encode_time_diag(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(10,canonical,60,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_time_diag(const uint8_t *in,size_t n,wire_payload_time_diag_t *p) {
 uint8_t canonical[60]; size_t result=0;
 if(!wire_pb_decode(10,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_time_diag(canonical,result,p);
}
#define WIRE_KIND_POSE 11U
#define WIRE_PAYLOAD_POSE_BYTES 35U
#define WIRE_CANONICAL_POSE_BYTES 26U
typedef struct {
 uint32_t ts;
 float roll;
 float pitch;
 float yaw;
 float velocity_x;
 float velocity_y;
 uint8_t attitude_valid;
 uint8_t velocity_vector_valid;
} wire_payload_pose_t;
static inline int wire_schema_valid_pose(const wire_payload_pose_t *p) {
 if(!p)return 0;
 if(isinf(p->roll))return 0;
 if(isinf(p->pitch))return 0;
 if(isinf(p->yaw))return 0;
 if(isinf(p->velocity_x))return 0;
 if(isinf(p->velocity_y))return 0;
 if(p->attitude_valid!=0U && p->attitude_valid!=1U)return 0;
 if(p->velocity_vector_valid!=0U && p->velocity_vector_valid!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_pose(uint8_t *out,size_t cap,const wire_payload_pose_t *p) {
 if(!out || cap<26U || !wire_schema_valid_pose(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->ts);
 wire_schema_put_f32(out+4,p->roll);
 wire_schema_put_f32(out+8,p->pitch);
 wire_schema_put_f32(out+12,p->yaw);
 wire_schema_put_f32(out+16,p->velocity_x);
 wire_schema_put_f32(out+20,p->velocity_y);
 out[24]=p->attitude_valid;
 out[25]=p->velocity_vector_valid;
 return 26U;
}
static inline int wire_canonical_decode_pose(const uint8_t *in,size_t n,wire_payload_pose_t *p) {
 if(!p || n!=26U || !in)return 0;
 p->ts=wire_v3_read_u32(in+0);
 p->roll=wire_schema_get_f32(in+4);
 p->pitch=wire_schema_get_f32(in+8);
 p->yaw=wire_schema_get_f32(in+12);
 p->velocity_x=wire_schema_get_f32(in+16);
 p->velocity_y=wire_schema_get_f32(in+20);
 p->attitude_valid=in[24];
 p->velocity_vector_valid=in[25];
 return wire_schema_valid_pose(p);
}
static inline size_t wire_schema_encode_pose(uint8_t *out,size_t cap,const wire_payload_pose_t *p) {
 uint8_t canonical[26]; size_t result=0;
 if(!wire_schema_valid_pose(p))return 0;
 (void)wire_canonical_encode_pose(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(11,canonical,26,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_pose(const uint8_t *in,size_t n,wire_payload_pose_t *p) {
 uint8_t canonical[26]; size_t result=0;
 if(!wire_pb_decode(11,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_pose(canonical,result,p);
}
#define WIRE_KIND_CLOCK_REF 12U
#define WIRE_PAYLOAD_CLOCK_REF_BYTES 195U
#define WIRE_CANONICAL_CLOCK_REF_BYTES 125U
typedef struct {
 uint32_t counter_epoch;
 uint16_t reference_id;
 uint32_t reference_epoch;
 uint32_t mapping_epoch;
 uint64_t map_sequence;
 uint64_t anchor_tick_us;
 int64_t anchor_tai_ns;
 uint32_t tick_hz;
 int64_t rate_correction_ppb;
 uint8_t rate_bound_known;
 uint32_t rate_error_ppb;
 uint64_t valid_from_tick_us;
 uint64_t valid_until_tick_us;
 uint8_t tai_valid;
 uint8_t utc_valid;
 int32_t tai_minus_utc_s;
 int16_t leap_state;
 uint8_t uncertainty_known;
 uint64_t uncertainty_ns;
 uint8_t qualification;
 uint8_t state;
 uint32_t reason_flags;
 uint32_t pps_sequence;
 uint8_t association_streak;
 uint32_t source_epoch;
 uint64_t timegps_sequence;
 uint64_t timtp_sequence;
 int32_t raw_qerr_ps;
 uint8_t qerr_valid;
 uint8_t integer_second_qualified;
} wire_payload_clock_ref_t;
static inline int wire_schema_valid_clock_ref(const wire_payload_clock_ref_t *p) {
 if(!p)return 0;
 if(p->tick_hz!=1000000U)return 0;
 if(p->rate_bound_known!=0U && p->rate_bound_known!=1U)return 0;
 if(p->tai_valid!=0U && p->tai_valid!=1U)return 0;
 if(p->utc_valid!=0U && p->utc_valid!=1U)return 0;
 if(p->leap_state!=-1 && p->leap_state!=0 && p->leap_state!=1 && p->leap_state!=2)return 0;
 if(p->uncertainty_known!=0U && p->uncertainty_known!=1U)return 0;
 if(p->qualification!=0U && p->qualification!=1U && p->qualification!=2U && p->qualification!=3U)return 0;
 if(p->state!=0U && p->state!=1U && p->state!=2U && p->state!=3U && p->state!=4U)return 0;
 if(p->qerr_valid!=0U && p->qerr_valid!=1U)return 0;
 if(p->integer_second_qualified!=0U && p->integer_second_qualified!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_clock_ref(uint8_t *out,size_t cap,const wire_payload_clock_ref_t *p) {
 if(!out || cap<125U || !wire_schema_valid_clock_ref(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->counter_epoch);
 wire_v3_write_u16(out+4,(uint16_t)p->reference_id);
 wire_v3_write_u32(out+6,(uint32_t)p->reference_epoch);
 wire_v3_write_u32(out+10,(uint32_t)p->mapping_epoch);
 wire_v3_write_u64(out+14,(uint64_t)p->map_sequence);
 wire_v3_write_u64(out+22,(uint64_t)p->anchor_tick_us);
 wire_v3_write_u64(out+30,(uint64_t)p->anchor_tai_ns);
 wire_v3_write_u32(out+38,(uint32_t)p->tick_hz);
 wire_v3_write_u64(out+42,(uint64_t)p->rate_correction_ppb);
 out[50]=p->rate_bound_known;
 wire_v3_write_u32(out+51,(uint32_t)p->rate_error_ppb);
 wire_v3_write_u64(out+55,(uint64_t)p->valid_from_tick_us);
 wire_v3_write_u64(out+63,(uint64_t)p->valid_until_tick_us);
 out[71]=p->tai_valid;
 out[72]=p->utc_valid;
 wire_v3_write_u32(out+73,(uint32_t)p->tai_minus_utc_s);
 wire_v3_write_u16(out+77,(uint16_t)p->leap_state);
 out[79]=p->uncertainty_known;
 wire_v3_write_u64(out+80,(uint64_t)p->uncertainty_ns);
 out[88]=p->qualification;
 out[89]=p->state;
 wire_v3_write_u32(out+90,(uint32_t)p->reason_flags);
 wire_v3_write_u32(out+94,(uint32_t)p->pps_sequence);
 out[98]=p->association_streak;
 wire_v3_write_u32(out+99,(uint32_t)p->source_epoch);
 wire_v3_write_u64(out+103,(uint64_t)p->timegps_sequence);
 wire_v3_write_u64(out+111,(uint64_t)p->timtp_sequence);
 wire_v3_write_u32(out+119,(uint32_t)p->raw_qerr_ps);
 out[123]=p->qerr_valid;
 out[124]=p->integer_second_qualified;
 return 125U;
}
static inline int wire_canonical_decode_clock_ref(const uint8_t *in,size_t n,wire_payload_clock_ref_t *p) {
 if(!p || n!=125U || !in)return 0;
 p->counter_epoch=wire_v3_read_u32(in+0);
 p->reference_id=wire_v3_read_u16(in+4);
 p->reference_epoch=wire_v3_read_u32(in+6);
 p->mapping_epoch=wire_v3_read_u32(in+10);
 p->map_sequence=wire_v3_read_u64(in+14);
 p->anchor_tick_us=wire_v3_read_u64(in+22);
 { uint64_t u=wire_v3_read_u64(in+30); memcpy(&p->anchor_tai_ns,&u,8); }
 p->tick_hz=wire_v3_read_u32(in+38);
 { uint64_t u=wire_v3_read_u64(in+42); memcpy(&p->rate_correction_ppb,&u,8); }
 p->rate_bound_known=in[50];
 p->rate_error_ppb=wire_v3_read_u32(in+51);
 p->valid_from_tick_us=wire_v3_read_u64(in+55);
 p->valid_until_tick_us=wire_v3_read_u64(in+63);
 p->tai_valid=in[71];
 p->utc_valid=in[72];
 { uint32_t u=wire_v3_read_u32(in+73); memcpy(&p->tai_minus_utc_s,&u,4); }
 { uint16_t u=wire_v3_read_u16(in+77); memcpy(&p->leap_state,&u,2); }
 p->uncertainty_known=in[79];
 p->uncertainty_ns=wire_v3_read_u64(in+80);
 p->qualification=in[88];
 p->state=in[89];
 p->reason_flags=wire_v3_read_u32(in+90);
 p->pps_sequence=wire_v3_read_u32(in+94);
 p->association_streak=in[98];
 p->source_epoch=wire_v3_read_u32(in+99);
 p->timegps_sequence=wire_v3_read_u64(in+103);
 p->timtp_sequence=wire_v3_read_u64(in+111);
 { uint32_t u=wire_v3_read_u32(in+119); memcpy(&p->raw_qerr_ps,&u,4); }
 p->qerr_valid=in[123];
 p->integer_second_qualified=in[124];
 return wire_schema_valid_clock_ref(p);
}
static inline size_t wire_schema_encode_clock_ref(uint8_t *out,size_t cap,const wire_payload_clock_ref_t *p) {
 uint8_t canonical[125]; size_t result=0;
 if(!wire_schema_valid_clock_ref(p))return 0;
 (void)wire_canonical_encode_clock_ref(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(12,canonical,125,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_clock_ref(const uint8_t *in,size_t n,wire_payload_clock_ref_t *p) {
 uint8_t canonical[125]; size_t result=0;
 if(!wire_pb_decode(12,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_clock_ref(canonical,result,p);
}
#define WIRE_KIND_TIMED_STATE 13U
#define WIRE_PAYLOAD_TIMED_STATE_BYTES 478U
#define WIRE_CANONICAL_TIMED_STATE_BYTES 320U
typedef struct {
 uint32_t localization_sequence;
 uint32_t heading_sequence;
 uint64_t pose_sequence;
 uint64_t evaluation_tick_us;
 uint32_t counter_epoch;
 uint32_t origin_epoch;
 uint8_t origin_valid;
 double origin_lat;
 double origin_lon;
 uint8_t continuous;
 uint8_t heading_reliable;
 uint8_t estimate_flags;
 uint64_t map_sequence;
 uint32_t reference_epoch;
 uint32_t mapping_epoch;
 uint8_t tai_valid;
 int64_t tai_ns;
 uint8_t utc_valid;
 uint8_t input_time_qualified;
 uint8_t input_uncertainty_known;
 uint64_t input_uncertainty_ns;
 uint16_t imu_raw_source_id;
 uint32_t imu_raw_source_epoch;
 uint64_t imu_raw_source_sequence;
 uint8_t imu_raw_event;
 uint64_t imu_raw_event_tick_us;
 uint64_t imu_raw_receive_tick_us;
 uint64_t imu_raw_interval_start_tick_us;
 uint64_t imu_raw_interval_end_tick_us;
 uint8_t imu_raw_event_time_valid;
 uint8_t imu_raw_physical_event_verified;
 uint8_t imu_raw_uncertainty_known;
 uint64_t imu_raw_uncertainty_ns;
 uint16_t imu_euler_source_id;
 uint32_t imu_euler_source_epoch;
 uint64_t imu_euler_source_sequence;
 uint8_t imu_euler_event;
 uint64_t imu_euler_event_tick_us;
 uint64_t imu_euler_receive_tick_us;
 uint64_t imu_euler_interval_start_tick_us;
 uint64_t imu_euler_interval_end_tick_us;
 uint8_t imu_euler_event_time_valid;
 uint8_t imu_euler_physical_event_verified;
 uint8_t imu_euler_uncertainty_known;
 uint64_t imu_euler_uncertainty_ns;
 uint16_t wheel_source_id;
 uint32_t wheel_source_epoch;
 uint64_t wheel_source_sequence;
 uint8_t wheel_event;
 uint64_t wheel_event_tick_us;
 uint64_t wheel_receive_tick_us;
 uint64_t wheel_interval_start_tick_us;
 uint64_t wheel_interval_end_tick_us;
 uint8_t wheel_event_time_valid;
 uint8_t wheel_physical_event_verified;
 uint8_t wheel_uncertainty_known;
 uint64_t wheel_uncertainty_ns;
 uint16_t gnss_aid_source_id;
 uint32_t gnss_aid_source_epoch;
 uint64_t gnss_aid_source_sequence;
 uint8_t gnss_aid_event;
 uint64_t gnss_aid_event_tick_us;
 uint64_t gnss_aid_receive_tick_us;
 uint64_t gnss_aid_interval_start_tick_us;
 uint64_t gnss_aid_interval_end_tick_us;
 uint8_t gnss_aid_event_time_valid;
 uint8_t gnss_aid_physical_event_verified;
 uint8_t gnss_aid_uncertainty_known;
 uint64_t gnss_aid_uncertainty_ns;
} wire_payload_timed_state_t;
static inline int wire_schema_valid_timed_state(const wire_payload_timed_state_t *p) {
 if(!p)return 0;
 if(p->origin_valid!=0U && p->origin_valid!=1U)return 0;
 if(isinf(p->origin_lat))return 0;
 if(isinf(p->origin_lon))return 0;
 if(p->continuous!=0U && p->continuous!=1U)return 0;
 if(p->heading_reliable!=0U && p->heading_reliable!=1U)return 0;
 if(p->tai_valid!=0U && p->tai_valid!=1U)return 0;
 if(p->utc_valid!=0U && p->utc_valid!=1U)return 0;
 if(p->input_time_qualified!=0U && p->input_time_qualified!=1U)return 0;
 if(p->input_uncertainty_known!=0U && p->input_uncertainty_known!=1U)return 0;
 if(p->imu_raw_event!=0U && p->imu_raw_event!=1U && p->imu_raw_event!=2U && p->imu_raw_event!=3U && p->imu_raw_event!=4U && p->imu_raw_event!=5U && p->imu_raw_event!=6U && p->imu_raw_event!=7U && p->imu_raw_event!=8U && p->imu_raw_event!=9U && p->imu_raw_event!=10U)return 0;
 if(p->imu_raw_event_time_valid!=0U && p->imu_raw_event_time_valid!=1U)return 0;
 if(p->imu_raw_physical_event_verified!=0U && p->imu_raw_physical_event_verified!=1U)return 0;
 if(p->imu_raw_uncertainty_known!=0U && p->imu_raw_uncertainty_known!=1U)return 0;
 if(p->imu_euler_event!=0U && p->imu_euler_event!=1U && p->imu_euler_event!=2U && p->imu_euler_event!=3U && p->imu_euler_event!=4U && p->imu_euler_event!=5U && p->imu_euler_event!=6U && p->imu_euler_event!=7U && p->imu_euler_event!=8U && p->imu_euler_event!=9U && p->imu_euler_event!=10U)return 0;
 if(p->imu_euler_event_time_valid!=0U && p->imu_euler_event_time_valid!=1U)return 0;
 if(p->imu_euler_physical_event_verified!=0U && p->imu_euler_physical_event_verified!=1U)return 0;
 if(p->imu_euler_uncertainty_known!=0U && p->imu_euler_uncertainty_known!=1U)return 0;
 if(p->wheel_event!=0U && p->wheel_event!=1U && p->wheel_event!=2U && p->wheel_event!=3U && p->wheel_event!=4U && p->wheel_event!=5U && p->wheel_event!=6U && p->wheel_event!=7U && p->wheel_event!=8U && p->wheel_event!=9U && p->wheel_event!=10U)return 0;
 if(p->wheel_event_time_valid!=0U && p->wheel_event_time_valid!=1U)return 0;
 if(p->wheel_physical_event_verified!=0U && p->wheel_physical_event_verified!=1U)return 0;
 if(p->wheel_uncertainty_known!=0U && p->wheel_uncertainty_known!=1U)return 0;
 if(p->gnss_aid_event!=0U && p->gnss_aid_event!=1U && p->gnss_aid_event!=2U && p->gnss_aid_event!=3U && p->gnss_aid_event!=4U && p->gnss_aid_event!=5U && p->gnss_aid_event!=6U && p->gnss_aid_event!=7U && p->gnss_aid_event!=8U && p->gnss_aid_event!=9U && p->gnss_aid_event!=10U)return 0;
 if(p->gnss_aid_event_time_valid!=0U && p->gnss_aid_event_time_valid!=1U)return 0;
 if(p->gnss_aid_physical_event_verified!=0U && p->gnss_aid_physical_event_verified!=1U)return 0;
 if(p->gnss_aid_uncertainty_known!=0U && p->gnss_aid_uncertainty_known!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_timed_state(uint8_t *out,size_t cap,const wire_payload_timed_state_t *p) {
 if(!out || cap<320U || !wire_schema_valid_timed_state(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->localization_sequence);
 wire_v3_write_u32(out+4,(uint32_t)p->heading_sequence);
 wire_v3_write_u64(out+8,(uint64_t)p->pose_sequence);
 wire_v3_write_u64(out+16,(uint64_t)p->evaluation_tick_us);
 wire_v3_write_u32(out+24,(uint32_t)p->counter_epoch);
 wire_v3_write_u32(out+28,(uint32_t)p->origin_epoch);
 out[32]=p->origin_valid;
 wire_schema_put_f64(out+33,p->origin_lat);
 wire_schema_put_f64(out+41,p->origin_lon);
 out[49]=p->continuous;
 out[50]=p->heading_reliable;
 out[51]=p->estimate_flags;
 wire_v3_write_u64(out+52,(uint64_t)p->map_sequence);
 wire_v3_write_u32(out+60,(uint32_t)p->reference_epoch);
 wire_v3_write_u32(out+64,(uint32_t)p->mapping_epoch);
 out[68]=p->tai_valid;
 wire_v3_write_u64(out+69,(uint64_t)p->tai_ns);
 out[77]=p->utc_valid;
 out[78]=p->input_time_qualified;
 out[79]=p->input_uncertainty_known;
 wire_v3_write_u64(out+80,(uint64_t)p->input_uncertainty_ns);
 wire_v3_write_u16(out+88,(uint16_t)p->imu_raw_source_id);
 wire_v3_write_u32(out+90,(uint32_t)p->imu_raw_source_epoch);
 wire_v3_write_u64(out+94,(uint64_t)p->imu_raw_source_sequence);
 out[102]=p->imu_raw_event;
 wire_v3_write_u64(out+103,(uint64_t)p->imu_raw_event_tick_us);
 wire_v3_write_u64(out+111,(uint64_t)p->imu_raw_receive_tick_us);
 wire_v3_write_u64(out+119,(uint64_t)p->imu_raw_interval_start_tick_us);
 wire_v3_write_u64(out+127,(uint64_t)p->imu_raw_interval_end_tick_us);
 out[135]=p->imu_raw_event_time_valid;
 out[136]=p->imu_raw_physical_event_verified;
 out[137]=p->imu_raw_uncertainty_known;
 wire_v3_write_u64(out+138,(uint64_t)p->imu_raw_uncertainty_ns);
 wire_v3_write_u16(out+146,(uint16_t)p->imu_euler_source_id);
 wire_v3_write_u32(out+148,(uint32_t)p->imu_euler_source_epoch);
 wire_v3_write_u64(out+152,(uint64_t)p->imu_euler_source_sequence);
 out[160]=p->imu_euler_event;
 wire_v3_write_u64(out+161,(uint64_t)p->imu_euler_event_tick_us);
 wire_v3_write_u64(out+169,(uint64_t)p->imu_euler_receive_tick_us);
 wire_v3_write_u64(out+177,(uint64_t)p->imu_euler_interval_start_tick_us);
 wire_v3_write_u64(out+185,(uint64_t)p->imu_euler_interval_end_tick_us);
 out[193]=p->imu_euler_event_time_valid;
 out[194]=p->imu_euler_physical_event_verified;
 out[195]=p->imu_euler_uncertainty_known;
 wire_v3_write_u64(out+196,(uint64_t)p->imu_euler_uncertainty_ns);
 wire_v3_write_u16(out+204,(uint16_t)p->wheel_source_id);
 wire_v3_write_u32(out+206,(uint32_t)p->wheel_source_epoch);
 wire_v3_write_u64(out+210,(uint64_t)p->wheel_source_sequence);
 out[218]=p->wheel_event;
 wire_v3_write_u64(out+219,(uint64_t)p->wheel_event_tick_us);
 wire_v3_write_u64(out+227,(uint64_t)p->wheel_receive_tick_us);
 wire_v3_write_u64(out+235,(uint64_t)p->wheel_interval_start_tick_us);
 wire_v3_write_u64(out+243,(uint64_t)p->wheel_interval_end_tick_us);
 out[251]=p->wheel_event_time_valid;
 out[252]=p->wheel_physical_event_verified;
 out[253]=p->wheel_uncertainty_known;
 wire_v3_write_u64(out+254,(uint64_t)p->wheel_uncertainty_ns);
 wire_v3_write_u16(out+262,(uint16_t)p->gnss_aid_source_id);
 wire_v3_write_u32(out+264,(uint32_t)p->gnss_aid_source_epoch);
 wire_v3_write_u64(out+268,(uint64_t)p->gnss_aid_source_sequence);
 out[276]=p->gnss_aid_event;
 wire_v3_write_u64(out+277,(uint64_t)p->gnss_aid_event_tick_us);
 wire_v3_write_u64(out+285,(uint64_t)p->gnss_aid_receive_tick_us);
 wire_v3_write_u64(out+293,(uint64_t)p->gnss_aid_interval_start_tick_us);
 wire_v3_write_u64(out+301,(uint64_t)p->gnss_aid_interval_end_tick_us);
 out[309]=p->gnss_aid_event_time_valid;
 out[310]=p->gnss_aid_physical_event_verified;
 out[311]=p->gnss_aid_uncertainty_known;
 wire_v3_write_u64(out+312,(uint64_t)p->gnss_aid_uncertainty_ns);
 return 320U;
}
static inline int wire_canonical_decode_timed_state(const uint8_t *in,size_t n,wire_payload_timed_state_t *p) {
 if(!p || n!=320U || !in)return 0;
 p->localization_sequence=wire_v3_read_u32(in+0);
 p->heading_sequence=wire_v3_read_u32(in+4);
 p->pose_sequence=wire_v3_read_u64(in+8);
 p->evaluation_tick_us=wire_v3_read_u64(in+16);
 p->counter_epoch=wire_v3_read_u32(in+24);
 p->origin_epoch=wire_v3_read_u32(in+28);
 p->origin_valid=in[32];
 p->origin_lat=wire_schema_get_f64(in+33);
 p->origin_lon=wire_schema_get_f64(in+41);
 p->continuous=in[49];
 p->heading_reliable=in[50];
 p->estimate_flags=in[51];
 p->map_sequence=wire_v3_read_u64(in+52);
 p->reference_epoch=wire_v3_read_u32(in+60);
 p->mapping_epoch=wire_v3_read_u32(in+64);
 p->tai_valid=in[68];
 { uint64_t u=wire_v3_read_u64(in+69); memcpy(&p->tai_ns,&u,8); }
 p->utc_valid=in[77];
 p->input_time_qualified=in[78];
 p->input_uncertainty_known=in[79];
 p->input_uncertainty_ns=wire_v3_read_u64(in+80);
 p->imu_raw_source_id=wire_v3_read_u16(in+88);
 p->imu_raw_source_epoch=wire_v3_read_u32(in+90);
 p->imu_raw_source_sequence=wire_v3_read_u64(in+94);
 p->imu_raw_event=in[102];
 p->imu_raw_event_tick_us=wire_v3_read_u64(in+103);
 p->imu_raw_receive_tick_us=wire_v3_read_u64(in+111);
 p->imu_raw_interval_start_tick_us=wire_v3_read_u64(in+119);
 p->imu_raw_interval_end_tick_us=wire_v3_read_u64(in+127);
 p->imu_raw_event_time_valid=in[135];
 p->imu_raw_physical_event_verified=in[136];
 p->imu_raw_uncertainty_known=in[137];
 p->imu_raw_uncertainty_ns=wire_v3_read_u64(in+138);
 p->imu_euler_source_id=wire_v3_read_u16(in+146);
 p->imu_euler_source_epoch=wire_v3_read_u32(in+148);
 p->imu_euler_source_sequence=wire_v3_read_u64(in+152);
 p->imu_euler_event=in[160];
 p->imu_euler_event_tick_us=wire_v3_read_u64(in+161);
 p->imu_euler_receive_tick_us=wire_v3_read_u64(in+169);
 p->imu_euler_interval_start_tick_us=wire_v3_read_u64(in+177);
 p->imu_euler_interval_end_tick_us=wire_v3_read_u64(in+185);
 p->imu_euler_event_time_valid=in[193];
 p->imu_euler_physical_event_verified=in[194];
 p->imu_euler_uncertainty_known=in[195];
 p->imu_euler_uncertainty_ns=wire_v3_read_u64(in+196);
 p->wheel_source_id=wire_v3_read_u16(in+204);
 p->wheel_source_epoch=wire_v3_read_u32(in+206);
 p->wheel_source_sequence=wire_v3_read_u64(in+210);
 p->wheel_event=in[218];
 p->wheel_event_tick_us=wire_v3_read_u64(in+219);
 p->wheel_receive_tick_us=wire_v3_read_u64(in+227);
 p->wheel_interval_start_tick_us=wire_v3_read_u64(in+235);
 p->wheel_interval_end_tick_us=wire_v3_read_u64(in+243);
 p->wheel_event_time_valid=in[251];
 p->wheel_physical_event_verified=in[252];
 p->wheel_uncertainty_known=in[253];
 p->wheel_uncertainty_ns=wire_v3_read_u64(in+254);
 p->gnss_aid_source_id=wire_v3_read_u16(in+262);
 p->gnss_aid_source_epoch=wire_v3_read_u32(in+264);
 p->gnss_aid_source_sequence=wire_v3_read_u64(in+268);
 p->gnss_aid_event=in[276];
 p->gnss_aid_event_tick_us=wire_v3_read_u64(in+277);
 p->gnss_aid_receive_tick_us=wire_v3_read_u64(in+285);
 p->gnss_aid_interval_start_tick_us=wire_v3_read_u64(in+293);
 p->gnss_aid_interval_end_tick_us=wire_v3_read_u64(in+301);
 p->gnss_aid_event_time_valid=in[309];
 p->gnss_aid_physical_event_verified=in[310];
 p->gnss_aid_uncertainty_known=in[311];
 p->gnss_aid_uncertainty_ns=wire_v3_read_u64(in+312);
 return wire_schema_valid_timed_state(p);
}
static inline size_t wire_schema_encode_timed_state(uint8_t *out,size_t cap,const wire_payload_timed_state_t *p) {
 uint8_t canonical[320]; size_t result=0;
 if(!wire_schema_valid_timed_state(p))return 0;
 (void)wire_canonical_encode_timed_state(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(13,canonical,320,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_timed_state(const uint8_t *in,size_t n,wire_payload_timed_state_t *p) {
 uint8_t canonical[320]; size_t result=0;
 if(!wire_pb_decode(13,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_timed_state(canonical,result,p);
}
#define WIRE_KIND_GNSS_CONFIG_AUDIT 14U
#define WIRE_PAYLOAD_GNSS_CONFIG_AUDIT_BYTES 56U
#define WIRE_CANONICAL_GNSS_CONFIG_AUDIT_BYTES 37U
typedef struct {
 uint16_t source_id;
 uint32_t source_epoch;
 uint8_t group;
 uint8_t status;
 uint32_t age_ms;
 uint8_t valid_mask;
 uint32_t value0;
 uint32_t value1;
 uint32_t value2;
 uint32_t value3;
 uint32_t value4;
 uint32_t value5;
} wire_payload_gnss_config_audit_t;
static inline int wire_schema_valid_gnss_config_audit(const wire_payload_gnss_config_audit_t *p) {
 if(!p)return 0;
 if(p->source_id!=10U && p->source_id!=11U)return 0;
 if(p->group!=0U && p->group!=1U && p->group!=2U && p->group!=3U && p->group!=4U && p->group!=5U && p->group!=6U && p->group!=7U)return 0;
 if(p->status!=0U && p->status!=1U && p->status!=2U && p->status!=3U && p->status!=4U && p->status!=5U)return 0;
 if(p->valid_mask>63U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_gnss_config_audit(uint8_t *out,size_t cap,const wire_payload_gnss_config_audit_t *p) {
 if(!out || cap<37U || !wire_schema_valid_gnss_config_audit(p))return 0;
 wire_v3_write_u16(out+0,(uint16_t)p->source_id);
 wire_v3_write_u32(out+2,(uint32_t)p->source_epoch);
 out[6]=p->group;
 out[7]=p->status;
 wire_v3_write_u32(out+8,(uint32_t)p->age_ms);
 out[12]=p->valid_mask;
 wire_v3_write_u32(out+13,(uint32_t)p->value0);
 wire_v3_write_u32(out+17,(uint32_t)p->value1);
 wire_v3_write_u32(out+21,(uint32_t)p->value2);
 wire_v3_write_u32(out+25,(uint32_t)p->value3);
 wire_v3_write_u32(out+29,(uint32_t)p->value4);
 wire_v3_write_u32(out+33,(uint32_t)p->value5);
 return 37U;
}
static inline int wire_canonical_decode_gnss_config_audit(const uint8_t *in,size_t n,wire_payload_gnss_config_audit_t *p) {
 if(!p || n!=37U || !in)return 0;
 p->source_id=wire_v3_read_u16(in+0);
 p->source_epoch=wire_v3_read_u32(in+2);
 p->group=in[6];
 p->status=in[7];
 p->age_ms=wire_v3_read_u32(in+8);
 p->valid_mask=in[12];
 p->value0=wire_v3_read_u32(in+13);
 p->value1=wire_v3_read_u32(in+17);
 p->value2=wire_v3_read_u32(in+21);
 p->value3=wire_v3_read_u32(in+25);
 p->value4=wire_v3_read_u32(in+29);
 p->value5=wire_v3_read_u32(in+33);
 return wire_schema_valid_gnss_config_audit(p);
}
static inline size_t wire_schema_encode_gnss_config_audit(uint8_t *out,size_t cap,const wire_payload_gnss_config_audit_t *p) {
 uint8_t canonical[37]; size_t result=0;
 if(!wire_schema_valid_gnss_config_audit(p))return 0;
 (void)wire_canonical_encode_gnss_config_audit(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(14,canonical,37,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_gnss_config_audit(const uint8_t *in,size_t n,wire_payload_gnss_config_audit_t *p) {
 uint8_t canonical[37]; size_t result=0;
 if(!wire_pb_decode(14,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_gnss_config_audit(canonical,result,p);
}
#define WIRE_KIND_HEADING_DIAG 15U
#define WIRE_PAYLOAD_HEADING_DIAG_BYTES 184U
#define WIRE_CANONICAL_HEADING_DIAG_BYTES 124U
typedef struct {
 uint32_t ts;
 uint32_t raw_ts;
 uint32_t euler_ts;
 uint32_t counter_epoch;
 uint64_t pose_sequence;
 uint32_t evaluation_age_us;
 uint32_t imu_source_epoch;
 uint64_t raw_sequence;
 uint64_t euler_sequence;
 uint32_t raw_receive_age_us;
 uint32_t euler_receive_age_us;
 uint16_t flags;
 float gyro_x_rps;
 float gyro_y_rps;
 float gyro_z_rps;
 float roll_rad;
 float pitch_rad;
 float raw_yaw_rate_dps;
 float applied_yaw_rate_dps;
 float turn_step_deg;
 double raw_turn_deg;
 double applied_turn_deg;
 float cal_scale;
 float cal_bias_dps;
 uint32_t cal_updates;
 uint32_t cal_rejected;
 uint8_t cal_window_count;
 uint8_t cal_stable_intervals;
} wire_payload_heading_diag_t;
static inline int wire_schema_valid_heading_diag(const wire_payload_heading_diag_t *p) {
 if(!p)return 0;
 if(isinf(p->gyro_x_rps))return 0;
 if(isinf(p->gyro_y_rps))return 0;
 if(isinf(p->gyro_z_rps))return 0;
 if(isinf(p->roll_rad))return 0;
 if(isinf(p->pitch_rad))return 0;
 if(isinf(p->raw_yaw_rate_dps))return 0;
 if(isinf(p->applied_yaw_rate_dps))return 0;
 if(isinf(p->turn_step_deg))return 0;
 if(isinf(p->raw_turn_deg))return 0;
 if(isinf(p->applied_turn_deg))return 0;
 if(isinf(p->cal_scale))return 0;
 if(isinf(p->cal_bias_dps))return 0;
 return 1;
}
static inline size_t wire_canonical_encode_heading_diag(uint8_t *out,size_t cap,const wire_payload_heading_diag_t *p) {
 if(!out || cap<124U || !wire_schema_valid_heading_diag(p))return 0;
 wire_v3_write_u32(out+0,(uint32_t)p->ts);
 wire_v3_write_u32(out+4,(uint32_t)p->raw_ts);
 wire_v3_write_u32(out+8,(uint32_t)p->euler_ts);
 wire_v3_write_u32(out+12,(uint32_t)p->counter_epoch);
 wire_v3_write_u64(out+16,(uint64_t)p->pose_sequence);
 wire_v3_write_u32(out+24,(uint32_t)p->evaluation_age_us);
 wire_v3_write_u32(out+28,(uint32_t)p->imu_source_epoch);
 wire_v3_write_u64(out+32,(uint64_t)p->raw_sequence);
 wire_v3_write_u64(out+40,(uint64_t)p->euler_sequence);
 wire_v3_write_u32(out+48,(uint32_t)p->raw_receive_age_us);
 wire_v3_write_u32(out+52,(uint32_t)p->euler_receive_age_us);
 wire_v3_write_u16(out+56,(uint16_t)p->flags);
 wire_schema_put_f32(out+58,p->gyro_x_rps);
 wire_schema_put_f32(out+62,p->gyro_y_rps);
 wire_schema_put_f32(out+66,p->gyro_z_rps);
 wire_schema_put_f32(out+70,p->roll_rad);
 wire_schema_put_f32(out+74,p->pitch_rad);
 wire_schema_put_f32(out+78,p->raw_yaw_rate_dps);
 wire_schema_put_f32(out+82,p->applied_yaw_rate_dps);
 wire_schema_put_f32(out+86,p->turn_step_deg);
 wire_schema_put_f64(out+90,p->raw_turn_deg);
 wire_schema_put_f64(out+98,p->applied_turn_deg);
 wire_schema_put_f32(out+106,p->cal_scale);
 wire_schema_put_f32(out+110,p->cal_bias_dps);
 wire_v3_write_u32(out+114,(uint32_t)p->cal_updates);
 wire_v3_write_u32(out+118,(uint32_t)p->cal_rejected);
 out[122]=p->cal_window_count;
 out[123]=p->cal_stable_intervals;
 return 124U;
}
static inline int wire_canonical_decode_heading_diag(const uint8_t *in,size_t n,wire_payload_heading_diag_t *p) {
 if(!p || n!=124U || !in)return 0;
 p->ts=wire_v3_read_u32(in+0);
 p->raw_ts=wire_v3_read_u32(in+4);
 p->euler_ts=wire_v3_read_u32(in+8);
 p->counter_epoch=wire_v3_read_u32(in+12);
 p->pose_sequence=wire_v3_read_u64(in+16);
 p->evaluation_age_us=wire_v3_read_u32(in+24);
 p->imu_source_epoch=wire_v3_read_u32(in+28);
 p->raw_sequence=wire_v3_read_u64(in+32);
 p->euler_sequence=wire_v3_read_u64(in+40);
 p->raw_receive_age_us=wire_v3_read_u32(in+48);
 p->euler_receive_age_us=wire_v3_read_u32(in+52);
 p->flags=wire_v3_read_u16(in+56);
 p->gyro_x_rps=wire_schema_get_f32(in+58);
 p->gyro_y_rps=wire_schema_get_f32(in+62);
 p->gyro_z_rps=wire_schema_get_f32(in+66);
 p->roll_rad=wire_schema_get_f32(in+70);
 p->pitch_rad=wire_schema_get_f32(in+74);
 p->raw_yaw_rate_dps=wire_schema_get_f32(in+78);
 p->applied_yaw_rate_dps=wire_schema_get_f32(in+82);
 p->turn_step_deg=wire_schema_get_f32(in+86);
 p->raw_turn_deg=wire_schema_get_f64(in+90);
 p->applied_turn_deg=wire_schema_get_f64(in+98);
 p->cal_scale=wire_schema_get_f32(in+106);
 p->cal_bias_dps=wire_schema_get_f32(in+110);
 p->cal_updates=wire_v3_read_u32(in+114);
 p->cal_rejected=wire_v3_read_u32(in+118);
 p->cal_window_count=in[122];
 p->cal_stable_intervals=in[123];
 return wire_schema_valid_heading_diag(p);
}
static inline size_t wire_schema_encode_heading_diag(uint8_t *out,size_t cap,const wire_payload_heading_diag_t *p) {
 uint8_t canonical[124]; size_t result=0;
 if(!wire_schema_valid_heading_diag(p))return 0;
 (void)wire_canonical_encode_heading_diag(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(15,canonical,124,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_heading_diag(const uint8_t *in,size_t n,wire_payload_heading_diag_t *p) {
 uint8_t canonical[124]; size_t result=0;
 if(!wire_pb_decode(15,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_heading_diag(canonical,result,p);
}
#define WIRE_KIND_PROBE_REQ 240U
#define WIRE_PAYLOAD_PROBE_REQ_BYTES 0U
#define WIRE_CANONICAL_PROBE_REQ_BYTES 0U
typedef struct {
 uint8_t unused;
} wire_payload_probe_req_t;
static inline int wire_schema_valid_probe_req(const wire_payload_probe_req_t *p) {
 if(!p)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_probe_req(uint8_t *out,size_t cap,const wire_payload_probe_req_t *p) {
 (void)out; (void)cap; (void)p;
 return 0U;
}
static inline int wire_canonical_decode_probe_req(const uint8_t *in,size_t n,wire_payload_probe_req_t *p) {
 if(!p || n!=0U)return 0;
 (void)in; p->unused=0;
 return wire_schema_valid_probe_req(p);
}
static inline size_t wire_schema_encode_probe_req(uint8_t *out,size_t cap,const wire_payload_probe_req_t *p) {
 uint8_t canonical[1]; size_t result=0;
 if(!wire_schema_valid_probe_req(p))return 0;
 (void)wire_canonical_encode_probe_req(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(240,canonical,0,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_probe_req(const uint8_t *in,size_t n,wire_payload_probe_req_t *p) {
 uint8_t canonical[1]; size_t result=0;
 if(!wire_pb_decode(240,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_probe_req(canonical,result,p);
}
#define WIRE_KIND_PROBE_REPLY 241U
#define WIRE_PAYLOAD_PROBE_REPLY_BYTES 31U
#define WIRE_CANONICAL_PROBE_REPLY_BYTES 28U
typedef struct {
 uint8_t echo_nonce[16];
 uint64_t m2_tick_us;
 uint32_t m3_delta_us;
} wire_payload_probe_reply_t;
static inline int wire_schema_valid_probe_reply(const wire_payload_probe_reply_t *p) {
 if(!p)return 0;
 if(p->m3_delta_us>200000U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_probe_reply(uint8_t *out,size_t cap,const wire_payload_probe_reply_t *p) {
 if(!out || cap<28U || !wire_schema_valid_probe_reply(p))return 0;
 memcpy(out+0,p->echo_nonce,16);
 wire_v3_write_u64(out+16,(uint64_t)p->m2_tick_us);
 wire_v3_write_u32(out+24,(uint32_t)p->m3_delta_us);
 return 28U;
}
static inline int wire_canonical_decode_probe_reply(const uint8_t *in,size_t n,wire_payload_probe_reply_t *p) {
 if(!p || n!=28U || !in)return 0;
 memcpy(p->echo_nonce,in+0,16);
 p->m2_tick_us=wire_v3_read_u64(in+16);
 p->m3_delta_us=wire_v3_read_u32(in+24);
 return wire_schema_valid_probe_reply(p);
}
static inline size_t wire_schema_encode_probe_reply(uint8_t *out,size_t cap,const wire_payload_probe_reply_t *p) {
 uint8_t canonical[28]; size_t result=0;
 if(!wire_schema_valid_probe_reply(p))return 0;
 (void)wire_canonical_encode_probe_reply(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(241,canonical,28,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_probe_reply(const uint8_t *in,size_t n,wire_payload_probe_reply_t *p) {
 uint8_t canonical[28]; size_t result=0;
 if(!wire_pb_decode(241,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_probe_reply(canonical,result,p);
}
#define WIRE_KIND_COARSE_UTC_SEED 242U
#define WIRE_PAYLOAD_COARSE_UTC_SEED_BYTES 33U
#define WIRE_CANONICAL_COARSE_UTC_SEED_BYTES 28U
typedef struct {
 uint8_t echo_host_nonce[16];
 int64_t utc_lower_ns;
 uint32_t interval_width_ns;
} wire_payload_coarse_utc_seed_t;
static inline int wire_schema_valid_coarse_utc_seed(const wire_payload_coarse_utc_seed_t *p) {
 if(!p)return 0;
 if(p->interval_width_ns>999999999U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_coarse_utc_seed(uint8_t *out,size_t cap,const wire_payload_coarse_utc_seed_t *p) {
 if(!out || cap<28U || !wire_schema_valid_coarse_utc_seed(p))return 0;
 memcpy(out+0,p->echo_host_nonce,16);
 wire_v3_write_u64(out+16,(uint64_t)p->utc_lower_ns);
 wire_v3_write_u32(out+24,(uint32_t)p->interval_width_ns);
 return 28U;
}
static inline int wire_canonical_decode_coarse_utc_seed(const uint8_t *in,size_t n,wire_payload_coarse_utc_seed_t *p) {
 if(!p || n!=28U || !in)return 0;
 memcpy(p->echo_host_nonce,in+0,16);
 { uint64_t u=wire_v3_read_u64(in+16); memcpy(&p->utc_lower_ns,&u,8); }
 p->interval_width_ns=wire_v3_read_u32(in+24);
 return wire_schema_valid_coarse_utc_seed(p);
}
static inline size_t wire_schema_encode_coarse_utc_seed(uint8_t *out,size_t cap,const wire_payload_coarse_utc_seed_t *p) {
 uint8_t canonical[28]; size_t result=0;
 if(!wire_schema_valid_coarse_utc_seed(p))return 0;
 (void)wire_canonical_encode_coarse_utc_seed(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(242,canonical,28,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_coarse_utc_seed(const uint8_t *in,size_t n,wire_payload_coarse_utc_seed_t *p) {
 uint8_t canonical[28]; size_t result=0;
 if(!wire_pb_decode(242,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_coarse_utc_seed(canonical,result,p);
}
#define WIRE_KIND_GNSS_RELAY_OPEN 243U
#define WIRE_PAYLOAD_GNSS_RELAY_OPEN_BYTES 31U
#define WIRE_CANONICAL_GNSS_RELAY_OPEN_BYTES 25U
typedef struct {
 uint8_t relay_nonce[16];
 uint8_t expected_uid[5];
 uint32_t target_epoch;
} wire_payload_gnss_relay_open_t;
static inline int wire_schema_valid_gnss_relay_open(const wire_payload_gnss_relay_open_t *p) {
 if(!p)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_gnss_relay_open(uint8_t *out,size_t cap,const wire_payload_gnss_relay_open_t *p) {
 if(!out || cap<25U || !wire_schema_valid_gnss_relay_open(p))return 0;
 memcpy(out+0,p->relay_nonce,16);
 memcpy(out+16,p->expected_uid,5);
 wire_v3_write_u32(out+21,(uint32_t)p->target_epoch);
 return 25U;
}
static inline int wire_canonical_decode_gnss_relay_open(const uint8_t *in,size_t n,wire_payload_gnss_relay_open_t *p) {
 if(!p || n!=25U || !in)return 0;
 memcpy(p->relay_nonce,in+0,16);
 memcpy(p->expected_uid,in+16,5);
 p->target_epoch=wire_v3_read_u32(in+21);
 return wire_schema_valid_gnss_relay_open(p);
}
static inline size_t wire_schema_encode_gnss_relay_open(uint8_t *out,size_t cap,const wire_payload_gnss_relay_open_t *p) {
 uint8_t canonical[25]; size_t result=0;
 if(!wire_schema_valid_gnss_relay_open(p))return 0;
 (void)wire_canonical_encode_gnss_relay_open(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(243,canonical,25,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_gnss_relay_open(const uint8_t *in,size_t n,wire_payload_gnss_relay_open_t *p) {
 uint8_t canonical[25]; size_t result=0;
 if(!wire_pb_decode(243,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_gnss_relay_open(canonical,result,p);
}
#define WIRE_KIND_GNSS_RTCM_FRAGMENT 244U
#define WIRE_PAYLOAD_GNSS_RTCM_FRAGMENT_BYTES 99U
#define WIRE_CANONICAL_GNSS_RTCM_FRAGMENT_BYTES 92U
typedef struct {
 uint8_t relay_nonce[16];
 uint32_t target_epoch;
 uint16_t offset;
 uint16_t total_length;
 uint16_t remaining_ttl_ms;
 wire_blob64_t data;
} wire_payload_gnss_rtcm_fragment_t;
static inline int wire_schema_valid_gnss_rtcm_fragment(const wire_payload_gnss_rtcm_fragment_t *p) {
 if(!p)return 0;
 if(p->offset>1028U)return 0;
 if(p->total_length<6 || p->total_length>1029)return 0;
 if(p->remaining_ttl_ms<1 || p->remaining_ttl_ms>1000)return 0;
 if(p->data.size>64U)return 0;
 if(p->data.size<1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_gnss_rtcm_fragment(uint8_t *out,size_t cap,const wire_payload_gnss_rtcm_fragment_t *p) {
 if(!out || cap<92U || !wire_schema_valid_gnss_rtcm_fragment(p))return 0;
 memcpy(out+0,p->relay_nonce,16);
 wire_v3_write_u32(out+16,(uint32_t)p->target_epoch);
 wire_v3_write_u16(out+20,(uint16_t)p->offset);
 wire_v3_write_u16(out+22,(uint16_t)p->total_length);
 wire_v3_write_u16(out+24,(uint16_t)p->remaining_ttl_ms);
 wire_v3_write_u16(out+26,p->data.size); memset(out+28,0,64); memcpy(out+28,p->data.bytes,p->data.size);
 return 92U;
}
static inline int wire_canonical_decode_gnss_rtcm_fragment(const uint8_t *in,size_t n,wire_payload_gnss_rtcm_fragment_t *p) {
 if(!p || n!=92U || !in)return 0;
 memcpy(p->relay_nonce,in+0,16);
 p->target_epoch=wire_v3_read_u32(in+16);
 p->offset=wire_v3_read_u16(in+20);
 p->total_length=wire_v3_read_u16(in+22);
 p->remaining_ttl_ms=wire_v3_read_u16(in+24);
 p->data.size=wire_v3_read_u16(in+26); memcpy(p->data.bytes,in+28,64);
 return wire_schema_valid_gnss_rtcm_fragment(p);
}
static inline size_t wire_schema_encode_gnss_rtcm_fragment(uint8_t *out,size_t cap,const wire_payload_gnss_rtcm_fragment_t *p) {
 uint8_t canonical[92]; size_t result=0;
 if(!wire_schema_valid_gnss_rtcm_fragment(p))return 0;
 (void)wire_canonical_encode_gnss_rtcm_fragment(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(244,canonical,92,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_gnss_rtcm_fragment(const uint8_t *in,size_t n,wire_payload_gnss_rtcm_fragment_t *p) {
 uint8_t canonical[92]; size_t result=0;
 if(!wire_pb_decode(244,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_gnss_rtcm_fragment(canonical,result,p);
}
#define WIRE_KIND_GNSS_RELAY_ACK 245U
#define WIRE_PAYLOAD_GNSS_RELAY_ACK_BYTES 33U
#define WIRE_CANONICAL_GNSS_RELAY_ACK_BYTES 25U
typedef struct {
 uint8_t relay_nonce[16];
 uint32_t target_epoch;
 uint16_t next_offset;
 uint8_t credit_bytes;
 uint8_t state;
 uint8_t reason;
} wire_payload_gnss_relay_ack_t;
static inline int wire_schema_valid_gnss_relay_ack(const wire_payload_gnss_relay_ack_t *p) {
 if(!p)return 0;
 if(p->next_offset>1029U)return 0;
 if(p->credit_bytes!=0U && p->credit_bytes!=64U)return 0;
 if(p->state!=0U && p->state!=1U && p->state!=2U && p->state!=3U && p->state!=4U && p->state!=5U && p->state!=6U)return 0;
 if(p->reason!=0U && p->reason!=1U && p->reason!=2U && p->reason!=3U && p->reason!=4U && p->reason!=5U && p->reason!=6U && p->reason!=7U && p->reason!=8U && p->reason!=9U && p->reason!=10U && p->reason!=11U && p->reason!=12U && p->reason!=13U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_gnss_relay_ack(uint8_t *out,size_t cap,const wire_payload_gnss_relay_ack_t *p) {
 if(!out || cap<25U || !wire_schema_valid_gnss_relay_ack(p))return 0;
 memcpy(out+0,p->relay_nonce,16);
 wire_v3_write_u32(out+16,(uint32_t)p->target_epoch);
 wire_v3_write_u16(out+20,(uint16_t)p->next_offset);
 out[22]=p->credit_bytes;
 out[23]=p->state;
 out[24]=p->reason;
 return 25U;
}
static inline int wire_canonical_decode_gnss_relay_ack(const uint8_t *in,size_t n,wire_payload_gnss_relay_ack_t *p) {
 if(!p || n!=25U || !in)return 0;
 memcpy(p->relay_nonce,in+0,16);
 p->target_epoch=wire_v3_read_u32(in+16);
 p->next_offset=wire_v3_read_u16(in+20);
 p->credit_bytes=in[22];
 p->state=in[23];
 p->reason=in[24];
 return wire_schema_valid_gnss_relay_ack(p);
}
static inline size_t wire_schema_encode_gnss_relay_ack(uint8_t *out,size_t cap,const wire_payload_gnss_relay_ack_t *p) {
 uint8_t canonical[25]; size_t result=0;
 if(!wire_schema_valid_gnss_relay_ack(p))return 0;
 (void)wire_canonical_encode_gnss_relay_ack(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(245,canonical,25,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_gnss_relay_ack(const uint8_t *in,size_t n,wire_payload_gnss_relay_ack_t *p) {
 uint8_t canonical[25]; size_t result=0;
 if(!wire_pb_decode(245,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_gnss_relay_ack(canonical,result,p);
}
#define WIRE_KIND_GNSS_GGA 246U
#define WIRE_PAYLOAD_GNSS_GGA_BYTES 198U
#define WIRE_CANONICAL_GNSS_GGA_BYTES 180U
typedef struct {
 uint8_t relay_nonce[16];
 uint32_t target_epoch;
 uint16_t target_source_id;
 uint8_t target_uid[5];
 uint32_t source_epoch;
 uint32_t configuration_sequence;
 uint32_t pvt_itow_ms;
 uint64_t pvt_received_tick_us;
 uint16_t pvt_receive_age_ms;
 uint8_t pvt_valid;
 wire_blob128_t gga;
} wire_payload_gnss_gga_t;
static inline int wire_schema_valid_gnss_gga(const wire_payload_gnss_gga_t *p) {
 if(!p)return 0;
 if(p->target_source_id!=10U && p->target_source_id!=11U)return 0;
 if(p->pvt_itow_ms>604799999U)return 0;
 if(p->pvt_receive_age_ms>1500U)return 0;
 if(p->pvt_valid!=0U && p->pvt_valid!=1U)return 0;
 if(p->gga.size>128U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_gnss_gga(uint8_t *out,size_t cap,const wire_payload_gnss_gga_t *p) {
 if(!out || cap<180U || !wire_schema_valid_gnss_gga(p))return 0;
 memcpy(out+0,p->relay_nonce,16);
 wire_v3_write_u32(out+16,(uint32_t)p->target_epoch);
 wire_v3_write_u16(out+20,(uint16_t)p->target_source_id);
 memcpy(out+22,p->target_uid,5);
 wire_v3_write_u32(out+27,(uint32_t)p->source_epoch);
 wire_v3_write_u32(out+31,(uint32_t)p->configuration_sequence);
 wire_v3_write_u32(out+35,(uint32_t)p->pvt_itow_ms);
 wire_v3_write_u64(out+39,(uint64_t)p->pvt_received_tick_us);
 wire_v3_write_u16(out+47,(uint16_t)p->pvt_receive_age_ms);
 out[49]=p->pvt_valid;
 wire_v3_write_u16(out+50,p->gga.size); memset(out+52,0,128); memcpy(out+52,p->gga.bytes,p->gga.size);
 return 180U;
}
static inline int wire_canonical_decode_gnss_gga(const uint8_t *in,size_t n,wire_payload_gnss_gga_t *p) {
 if(!p || n!=180U || !in)return 0;
 memcpy(p->relay_nonce,in+0,16);
 p->target_epoch=wire_v3_read_u32(in+16);
 p->target_source_id=wire_v3_read_u16(in+20);
 memcpy(p->target_uid,in+22,5);
 p->source_epoch=wire_v3_read_u32(in+27);
 p->configuration_sequence=wire_v3_read_u32(in+31);
 p->pvt_itow_ms=wire_v3_read_u32(in+35);
 p->pvt_received_tick_us=wire_v3_read_u64(in+39);
 p->pvt_receive_age_ms=wire_v3_read_u16(in+47);
 p->pvt_valid=in[49];
 p->gga.size=wire_v3_read_u16(in+50); memcpy(p->gga.bytes,in+52,128);
 return wire_schema_valid_gnss_gga(p);
}
static inline size_t wire_schema_encode_gnss_gga(uint8_t *out,size_t cap,const wire_payload_gnss_gga_t *p) {
 uint8_t canonical[180]; size_t result=0;
 if(!wire_schema_valid_gnss_gga(p))return 0;
 (void)wire_canonical_encode_gnss_gga(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(246,canonical,180,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_gnss_gga(const uint8_t *in,size_t n,wire_payload_gnss_gga_t *p) {
 uint8_t canonical[180]; size_t result=0;
 if(!wire_pb_decode(246,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_gnss_gga(canonical,result,p);
}
#define WIRE_KIND_GNSS_RELAY_STATUS 247U
#define WIRE_PAYLOAD_GNSS_RELAY_STATUS_BYTES 63U
#define WIRE_CANONICAL_GNSS_RELAY_STATUS_BYTES 40U
typedef struct {
 uint16_t source_id;
 uint32_t source_epoch;
 uint32_t target_epoch;
 uint8_t receiver_uid[5];
 uint8_t receiver_uart;
 uint32_t uart_baud;
 uint8_t proof_flags;
 uint8_t moving_rate;
 uint32_t configuration_sequence;
 uint32_t proof_age_ms;
 uint8_t role;
 uint8_t reason;
 uint32_t tx_completed_frames;
 uint32_t tx_failed_frames;
} wire_payload_gnss_relay_status_t;
static inline int wire_schema_valid_gnss_relay_status(const wire_payload_gnss_relay_status_t *p) {
 if(!p)return 0;
 if(p->source_id!=10U && p->source_id!=11U)return 0;
 if(p->receiver_uart!=0U && p->receiver_uart!=1U && p->receiver_uart!=2U)return 0;
 if(p->role!=0U && p->role!=1U && p->role!=2U)return 0;
 if(p->reason!=0U && p->reason!=1U && p->reason!=2U && p->reason!=3U && p->reason!=4U && p->reason!=5U && p->reason!=6U && p->reason!=7U && p->reason!=8U && p->reason!=9U && p->reason!=10U && p->reason!=11U && p->reason!=12U && p->reason!=13U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_gnss_relay_status(uint8_t *out,size_t cap,const wire_payload_gnss_relay_status_t *p) {
 if(!out || cap<40U || !wire_schema_valid_gnss_relay_status(p))return 0;
 wire_v3_write_u16(out+0,(uint16_t)p->source_id);
 wire_v3_write_u32(out+2,(uint32_t)p->source_epoch);
 wire_v3_write_u32(out+6,(uint32_t)p->target_epoch);
 memcpy(out+10,p->receiver_uid,5);
 out[15]=p->receiver_uart;
 wire_v3_write_u32(out+16,(uint32_t)p->uart_baud);
 out[20]=p->proof_flags;
 out[21]=p->moving_rate;
 wire_v3_write_u32(out+22,(uint32_t)p->configuration_sequence);
 wire_v3_write_u32(out+26,(uint32_t)p->proof_age_ms);
 out[30]=p->role;
 out[31]=p->reason;
 wire_v3_write_u32(out+32,(uint32_t)p->tx_completed_frames);
 wire_v3_write_u32(out+36,(uint32_t)p->tx_failed_frames);
 return 40U;
}
static inline int wire_canonical_decode_gnss_relay_status(const uint8_t *in,size_t n,wire_payload_gnss_relay_status_t *p) {
 if(!p || n!=40U || !in)return 0;
 p->source_id=wire_v3_read_u16(in+0);
 p->source_epoch=wire_v3_read_u32(in+2);
 p->target_epoch=wire_v3_read_u32(in+6);
 memcpy(p->receiver_uid,in+10,5);
 p->receiver_uart=in[15];
 p->uart_baud=wire_v3_read_u32(in+16);
 p->proof_flags=in[20];
 p->moving_rate=in[21];
 p->configuration_sequence=wire_v3_read_u32(in+22);
 p->proof_age_ms=wire_v3_read_u32(in+26);
 p->role=in[30];
 p->reason=in[31];
 p->tx_completed_frames=wire_v3_read_u32(in+32);
 p->tx_failed_frames=wire_v3_read_u32(in+36);
 return wire_schema_valid_gnss_relay_status(p);
}
static inline size_t wire_schema_encode_gnss_relay_status(uint8_t *out,size_t cap,const wire_payload_gnss_relay_status_t *p) {
 uint8_t canonical[40]; size_t result=0;
 if(!wire_schema_valid_gnss_relay_status(p))return 0;
 (void)wire_canonical_encode_gnss_relay_status(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(247,canonical,40,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_gnss_relay_status(const uint8_t *in,size_t n,wire_payload_gnss_relay_status_t *p) {
 uint8_t canonical[40]; size_t result=0;
 if(!wire_pb_decode(247,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_gnss_relay_status(canonical,result,p);
}
#define WIRE_KIND_GNSS_RELAY_CLOSE 248U
#define WIRE_PAYLOAD_GNSS_RELAY_CLOSE_BYTES 18U
#define WIRE_CANONICAL_GNSS_RELAY_CLOSE_BYTES 16U
typedef struct {
 uint8_t relay_nonce[16];
} wire_payload_gnss_relay_close_t;
static inline int wire_schema_valid_gnss_relay_close(const wire_payload_gnss_relay_close_t *p) {
 if(!p)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_gnss_relay_close(uint8_t *out,size_t cap,const wire_payload_gnss_relay_close_t *p) {
 if(!out || cap<16U || !wire_schema_valid_gnss_relay_close(p))return 0;
 memcpy(out+0,p->relay_nonce,16);
 return 16U;
}
static inline int wire_canonical_decode_gnss_relay_close(const uint8_t *in,size_t n,wire_payload_gnss_relay_close_t *p) {
 if(!p || n!=16U || !in)return 0;
 memcpy(p->relay_nonce,in+0,16);
 return wire_schema_valid_gnss_relay_close(p);
}
static inline size_t wire_schema_encode_gnss_relay_close(uint8_t *out,size_t cap,const wire_payload_gnss_relay_close_t *p) {
 uint8_t canonical[16]; size_t result=0;
 if(!wire_schema_valid_gnss_relay_close(p))return 0;
 (void)wire_canonical_encode_gnss_relay_close(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(248,canonical,16,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_gnss_relay_close(const uint8_t *in,size_t n,wire_payload_gnss_relay_close_t *p) {
 uint8_t canonical[16]; size_t result=0;
 if(!wire_pb_decode(248,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_gnss_relay_close(canonical,result,p);
}
#define WIRE_KIND_GNSS_PVT 16U
#define WIRE_PAYLOAD_GNSS_PVT_BYTES 132U
#define WIRE_CANONICAL_GNSS_PVT_BYTES 90U
typedef struct {
 uint16_t source_id;
 uint32_t counter_epoch;
 uint32_t source_epoch;
 uint64_t source_sequence;
 uint32_t itow_ms;
 uint64_t received_tick_us;
 uint32_t receive_age_ms;
 double latitude_deg;
 double longitude_deg;
 double ellipsoid_height_m;
 float velocity_east_mps;
 float velocity_north_mps;
 float velocity_up_mps;
 float horizontal_accuracy_m;
 float vertical_accuracy_m;
 float speed_accuracy_mps;
 uint8_t fix_type;
 uint8_t rtk_status;
 uint8_t num_sv;
 uint8_t fix_ok;
 uint8_t differential;
 uint8_t position_valid;
 uint8_t velocity_valid;
 uint8_t receive_time_valid;
} wire_payload_gnss_pvt_t;
static inline int wire_schema_valid_gnss_pvt(const wire_payload_gnss_pvt_t *p) {
 if(!p)return 0;
 if(p->source_id!=10U && p->source_id!=11U)return 0;
 if(p->itow_ms>604799999U)return 0;
 if(isinf(p->latitude_deg))return 0;
 if(isinf(p->longitude_deg))return 0;
 if(isinf(p->ellipsoid_height_m))return 0;
 if(isinf(p->velocity_east_mps))return 0;
 if(isinf(p->velocity_north_mps))return 0;
 if(isinf(p->velocity_up_mps))return 0;
 if(isinf(p->horizontal_accuracy_m))return 0;
 if(isinf(p->vertical_accuracy_m))return 0;
 if(isinf(p->speed_accuracy_mps))return 0;
 if(p->rtk_status!=0U && p->rtk_status!=1U && p->rtk_status!=2U && p->rtk_status!=3U)return 0;
 if(p->fix_ok!=0U && p->fix_ok!=1U)return 0;
 if(p->differential!=0U && p->differential!=1U)return 0;
 if(p->position_valid!=0U && p->position_valid!=1U)return 0;
 if(p->velocity_valid!=0U && p->velocity_valid!=1U)return 0;
 if(p->receive_time_valid!=0U && p->receive_time_valid!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_gnss_pvt(uint8_t *out,size_t cap,const wire_payload_gnss_pvt_t *p) {
 if(!out || cap<90U || !wire_schema_valid_gnss_pvt(p))return 0;
 wire_v3_write_u16(out+0,(uint16_t)p->source_id);
 wire_v3_write_u32(out+2,(uint32_t)p->counter_epoch);
 wire_v3_write_u32(out+6,(uint32_t)p->source_epoch);
 wire_v3_write_u64(out+10,(uint64_t)p->source_sequence);
 wire_v3_write_u32(out+18,(uint32_t)p->itow_ms);
 wire_v3_write_u64(out+22,(uint64_t)p->received_tick_us);
 wire_v3_write_u32(out+30,(uint32_t)p->receive_age_ms);
 wire_schema_put_f64(out+34,p->latitude_deg);
 wire_schema_put_f64(out+42,p->longitude_deg);
 wire_schema_put_f64(out+50,p->ellipsoid_height_m);
 wire_schema_put_f32(out+58,p->velocity_east_mps);
 wire_schema_put_f32(out+62,p->velocity_north_mps);
 wire_schema_put_f32(out+66,p->velocity_up_mps);
 wire_schema_put_f32(out+70,p->horizontal_accuracy_m);
 wire_schema_put_f32(out+74,p->vertical_accuracy_m);
 wire_schema_put_f32(out+78,p->speed_accuracy_mps);
 out[82]=p->fix_type;
 out[83]=p->rtk_status;
 out[84]=p->num_sv;
 out[85]=p->fix_ok;
 out[86]=p->differential;
 out[87]=p->position_valid;
 out[88]=p->velocity_valid;
 out[89]=p->receive_time_valid;
 return 90U;
}
static inline int wire_canonical_decode_gnss_pvt(const uint8_t *in,size_t n,wire_payload_gnss_pvt_t *p) {
 if(!p || n!=90U || !in)return 0;
 p->source_id=wire_v3_read_u16(in+0);
 p->counter_epoch=wire_v3_read_u32(in+2);
 p->source_epoch=wire_v3_read_u32(in+6);
 p->source_sequence=wire_v3_read_u64(in+10);
 p->itow_ms=wire_v3_read_u32(in+18);
 p->received_tick_us=wire_v3_read_u64(in+22);
 p->receive_age_ms=wire_v3_read_u32(in+30);
 p->latitude_deg=wire_schema_get_f64(in+34);
 p->longitude_deg=wire_schema_get_f64(in+42);
 p->ellipsoid_height_m=wire_schema_get_f64(in+50);
 p->velocity_east_mps=wire_schema_get_f32(in+58);
 p->velocity_north_mps=wire_schema_get_f32(in+62);
 p->velocity_up_mps=wire_schema_get_f32(in+66);
 p->horizontal_accuracy_m=wire_schema_get_f32(in+70);
 p->vertical_accuracy_m=wire_schema_get_f32(in+74);
 p->speed_accuracy_mps=wire_schema_get_f32(in+78);
 p->fix_type=in[82];
 p->rtk_status=in[83];
 p->num_sv=in[84];
 p->fix_ok=in[85];
 p->differential=in[86];
 p->position_valid=in[87];
 p->velocity_valid=in[88];
 p->receive_time_valid=in[89];
 return wire_schema_valid_gnss_pvt(p);
}
static inline size_t wire_schema_encode_gnss_pvt(uint8_t *out,size_t cap,const wire_payload_gnss_pvt_t *p) {
 uint8_t canonical[90]; size_t result=0;
 if(!wire_schema_valid_gnss_pvt(p))return 0;
 (void)wire_canonical_encode_gnss_pvt(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(16,canonical,90,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_gnss_pvt(const uint8_t *in,size_t n,wire_payload_gnss_pvt_t *p) {
 uint8_t canonical[90]; size_t result=0;
 if(!wire_pb_decode(16,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_gnss_pvt(canonical,result,p);
}
#define WIRE_KIND_RAW_IMU 17U
#define WIRE_PAYLOAD_RAW_IMU_BYTES 76U
#define WIRE_CANONICAL_RAW_IMU_BYTES 56U
typedef struct {
 uint16_t source_id;
 uint32_t counter_epoch;
 uint32_t source_epoch;
 uint64_t source_sequence;
 uint64_t received_tick_us;
 uint32_t receive_age_ms;
 float accel_x_mps2;
 float accel_y_mps2;
 float accel_z_mps2;
 float gyro_x_rps;
 float gyro_y_rps;
 float gyro_z_rps;
 uint8_t raw_valid;
 uint8_t receive_time_valid;
} wire_payload_raw_imu_t;
static inline int wire_schema_valid_raw_imu(const wire_payload_raw_imu_t *p) {
 if(!p)return 0;
 if(p->source_id!=20U)return 0;
 if(isinf(p->accel_x_mps2))return 0;
 if(isinf(p->accel_y_mps2))return 0;
 if(isinf(p->accel_z_mps2))return 0;
 if(isinf(p->gyro_x_rps))return 0;
 if(isinf(p->gyro_y_rps))return 0;
 if(isinf(p->gyro_z_rps))return 0;
 if(p->raw_valid!=0U && p->raw_valid!=1U)return 0;
 if(p->receive_time_valid!=0U && p->receive_time_valid!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_raw_imu(uint8_t *out,size_t cap,const wire_payload_raw_imu_t *p) {
 if(!out || cap<56U || !wire_schema_valid_raw_imu(p))return 0;
 wire_v3_write_u16(out+0,(uint16_t)p->source_id);
 wire_v3_write_u32(out+2,(uint32_t)p->counter_epoch);
 wire_v3_write_u32(out+6,(uint32_t)p->source_epoch);
 wire_v3_write_u64(out+10,(uint64_t)p->source_sequence);
 wire_v3_write_u64(out+18,(uint64_t)p->received_tick_us);
 wire_v3_write_u32(out+26,(uint32_t)p->receive_age_ms);
 wire_schema_put_f32(out+30,p->accel_x_mps2);
 wire_schema_put_f32(out+34,p->accel_y_mps2);
 wire_schema_put_f32(out+38,p->accel_z_mps2);
 wire_schema_put_f32(out+42,p->gyro_x_rps);
 wire_schema_put_f32(out+46,p->gyro_y_rps);
 wire_schema_put_f32(out+50,p->gyro_z_rps);
 out[54]=p->raw_valid;
 out[55]=p->receive_time_valid;
 return 56U;
}
static inline int wire_canonical_decode_raw_imu(const uint8_t *in,size_t n,wire_payload_raw_imu_t *p) {
 if(!p || n!=56U || !in)return 0;
 p->source_id=wire_v3_read_u16(in+0);
 p->counter_epoch=wire_v3_read_u32(in+2);
 p->source_epoch=wire_v3_read_u32(in+6);
 p->source_sequence=wire_v3_read_u64(in+10);
 p->received_tick_us=wire_v3_read_u64(in+18);
 p->receive_age_ms=wire_v3_read_u32(in+26);
 p->accel_x_mps2=wire_schema_get_f32(in+30);
 p->accel_y_mps2=wire_schema_get_f32(in+34);
 p->accel_z_mps2=wire_schema_get_f32(in+38);
 p->gyro_x_rps=wire_schema_get_f32(in+42);
 p->gyro_y_rps=wire_schema_get_f32(in+46);
 p->gyro_z_rps=wire_schema_get_f32(in+50);
 p->raw_valid=in[54];
 p->receive_time_valid=in[55];
 return wire_schema_valid_raw_imu(p);
}
static inline size_t wire_schema_encode_raw_imu(uint8_t *out,size_t cap,const wire_payload_raw_imu_t *p) {
 uint8_t canonical[56]; size_t result=0;
 if(!wire_schema_valid_raw_imu(p))return 0;
 (void)wire_canonical_encode_raw_imu(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(17,canonical,56,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_raw_imu(const uint8_t *in,size_t n,wire_payload_raw_imu_t *p) {
 uint8_t canonical[56]; size_t result=0;
 if(!wire_pb_decode(17,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_raw_imu(canonical,result,p);
}
#define WIRE_KIND_RAW_WHEEL 18U
#define WIRE_PAYLOAD_RAW_WHEEL_BYTES 112U
#define WIRE_CANONICAL_RAW_WHEEL_BYTES 75U
typedef struct {
 uint16_t source_id;
 uint32_t counter_epoch;
 uint32_t source_epoch;
 uint64_t source_sequence;
 uint64_t received_tick_us;
 uint32_t receive_age_ms;
 uint64_t interval_start_tick_us;
 uint64_t interval_end_tick_us;
 float left_mps;
 float right_mps;
 uint32_t left_pulse_count;
 uint32_t right_pulse_count;
 uint32_t left_age_ms;
 uint32_t right_age_ms;
 uint8_t left_valid;
 uint8_t right_valid;
 uint8_t direction_mismatch;
 uint8_t event_time_valid;
 uint8_t receive_time_valid;
} wire_payload_raw_wheel_t;
static inline int wire_schema_valid_raw_wheel(const wire_payload_raw_wheel_t *p) {
 if(!p)return 0;
 if(p->source_id!=30U)return 0;
 if(isinf(p->left_mps))return 0;
 if(isinf(p->right_mps))return 0;
 if(p->left_valid!=0U && p->left_valid!=1U)return 0;
 if(p->right_valid!=0U && p->right_valid!=1U)return 0;
 if(p->direction_mismatch!=0U && p->direction_mismatch!=1U)return 0;
 if(p->event_time_valid!=0U && p->event_time_valid!=1U)return 0;
 if(p->receive_time_valid!=0U && p->receive_time_valid!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_raw_wheel(uint8_t *out,size_t cap,const wire_payload_raw_wheel_t *p) {
 if(!out || cap<75U || !wire_schema_valid_raw_wheel(p))return 0;
 wire_v3_write_u16(out+0,(uint16_t)p->source_id);
 wire_v3_write_u32(out+2,(uint32_t)p->counter_epoch);
 wire_v3_write_u32(out+6,(uint32_t)p->source_epoch);
 wire_v3_write_u64(out+10,(uint64_t)p->source_sequence);
 wire_v3_write_u64(out+18,(uint64_t)p->received_tick_us);
 wire_v3_write_u32(out+26,(uint32_t)p->receive_age_ms);
 wire_v3_write_u64(out+30,(uint64_t)p->interval_start_tick_us);
 wire_v3_write_u64(out+38,(uint64_t)p->interval_end_tick_us);
 wire_schema_put_f32(out+46,p->left_mps);
 wire_schema_put_f32(out+50,p->right_mps);
 wire_v3_write_u32(out+54,(uint32_t)p->left_pulse_count);
 wire_v3_write_u32(out+58,(uint32_t)p->right_pulse_count);
 wire_v3_write_u32(out+62,(uint32_t)p->left_age_ms);
 wire_v3_write_u32(out+66,(uint32_t)p->right_age_ms);
 out[70]=p->left_valid;
 out[71]=p->right_valid;
 out[72]=p->direction_mismatch;
 out[73]=p->event_time_valid;
 out[74]=p->receive_time_valid;
 return 75U;
}
static inline int wire_canonical_decode_raw_wheel(const uint8_t *in,size_t n,wire_payload_raw_wheel_t *p) {
 if(!p || n!=75U || !in)return 0;
 p->source_id=wire_v3_read_u16(in+0);
 p->counter_epoch=wire_v3_read_u32(in+2);
 p->source_epoch=wire_v3_read_u32(in+6);
 p->source_sequence=wire_v3_read_u64(in+10);
 p->received_tick_us=wire_v3_read_u64(in+18);
 p->receive_age_ms=wire_v3_read_u32(in+26);
 p->interval_start_tick_us=wire_v3_read_u64(in+30);
 p->interval_end_tick_us=wire_v3_read_u64(in+38);
 p->left_mps=wire_schema_get_f32(in+46);
 p->right_mps=wire_schema_get_f32(in+50);
 p->left_pulse_count=wire_v3_read_u32(in+54);
 p->right_pulse_count=wire_v3_read_u32(in+58);
 p->left_age_ms=wire_v3_read_u32(in+62);
 p->right_age_ms=wire_v3_read_u32(in+66);
 p->left_valid=in[70];
 p->right_valid=in[71];
 p->direction_mismatch=in[72];
 p->event_time_valid=in[73];
 p->receive_time_valid=in[74];
 return wire_schema_valid_raw_wheel(p);
}
static inline size_t wire_schema_encode_raw_wheel(uint8_t *out,size_t cap,const wire_payload_raw_wheel_t *p) {
 uint8_t canonical[75]; size_t result=0;
 if(!wire_schema_valid_raw_wheel(p))return 0;
 (void)wire_canonical_encode_raw_wheel(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(18,canonical,75,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_raw_wheel(const uint8_t *in,size_t n,wire_payload_raw_wheel_t *p) {
 uint8_t canonical[75]; size_t result=0;
 if(!wire_pb_decode(18,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_raw_wheel(canonical,result,p);
}
#define WIRE_KIND_RAW_MAG 19U
#define WIRE_PAYLOAD_RAW_MAG_BYTES 61U
#define WIRE_CANONICAL_RAW_MAG_BYTES 44U
typedef struct {
 uint16_t source_id;
 uint32_t counter_epoch;
 uint32_t source_epoch;
 uint64_t source_sequence;
 uint64_t received_tick_us;
 uint32_t receive_age_ms;
 float mag_x_ut;
 float mag_y_ut;
 float mag_z_ut;
 uint8_t raw_valid;
 uint8_t receive_time_valid;
} wire_payload_raw_mag_t;
static inline int wire_schema_valid_raw_mag(const wire_payload_raw_mag_t *p) {
 if(!p)return 0;
 if(p->source_id!=20U)return 0;
 if(isinf(p->mag_x_ut))return 0;
 if(isinf(p->mag_y_ut))return 0;
 if(isinf(p->mag_z_ut))return 0;
 if(p->raw_valid!=0U && p->raw_valid!=1U)return 0;
 if(p->receive_time_valid!=0U && p->receive_time_valid!=1U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_raw_mag(uint8_t *out,size_t cap,const wire_payload_raw_mag_t *p) {
 if(!out || cap<44U || !wire_schema_valid_raw_mag(p))return 0;
 wire_v3_write_u16(out+0,(uint16_t)p->source_id);
 wire_v3_write_u32(out+2,(uint32_t)p->counter_epoch);
 wire_v3_write_u32(out+6,(uint32_t)p->source_epoch);
 wire_v3_write_u64(out+10,(uint64_t)p->source_sequence);
 wire_v3_write_u64(out+18,(uint64_t)p->received_tick_us);
 wire_v3_write_u32(out+26,(uint32_t)p->receive_age_ms);
 wire_schema_put_f32(out+30,p->mag_x_ut);
 wire_schema_put_f32(out+34,p->mag_y_ut);
 wire_schema_put_f32(out+38,p->mag_z_ut);
 out[42]=p->raw_valid;
 out[43]=p->receive_time_valid;
 return 44U;
}
static inline int wire_canonical_decode_raw_mag(const uint8_t *in,size_t n,wire_payload_raw_mag_t *p) {
 if(!p || n!=44U || !in)return 0;
 p->source_id=wire_v3_read_u16(in+0);
 p->counter_epoch=wire_v3_read_u32(in+2);
 p->source_epoch=wire_v3_read_u32(in+6);
 p->source_sequence=wire_v3_read_u64(in+10);
 p->received_tick_us=wire_v3_read_u64(in+18);
 p->receive_age_ms=wire_v3_read_u32(in+26);
 p->mag_x_ut=wire_schema_get_f32(in+30);
 p->mag_y_ut=wire_schema_get_f32(in+34);
 p->mag_z_ut=wire_schema_get_f32(in+38);
 p->raw_valid=in[42];
 p->receive_time_valid=in[43];
 return wire_schema_valid_raw_mag(p);
}
static inline size_t wire_schema_encode_raw_mag(uint8_t *out,size_t cap,const wire_payload_raw_mag_t *p) {
 uint8_t canonical[44]; size_t result=0;
 if(!wire_schema_valid_raw_mag(p))return 0;
 (void)wire_canonical_encode_raw_mag(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(19,canonical,44,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_raw_mag(const uint8_t *in,size_t n,wire_payload_raw_mag_t *p) {
 uint8_t canonical[44]; size_t result=0;
 if(!wire_pb_decode(19,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_raw_mag(canonical,result,p);
}
#define WIRE_KIND_BOOT_ENTER_REQ 249U
#define WIRE_PAYLOAD_BOOT_ENTER_REQ_BYTES 18U
#define WIRE_CANONICAL_BOOT_ENTER_REQ_BYTES 16U
typedef struct {
 uint8_t request_nonce[16];
} wire_payload_boot_enter_req_t;
static inline int wire_schema_valid_boot_enter_req(const wire_payload_boot_enter_req_t *p) {
 if(!p)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_boot_enter_req(uint8_t *out,size_t cap,const wire_payload_boot_enter_req_t *p) {
 if(!out || cap<16U || !wire_schema_valid_boot_enter_req(p))return 0;
 memcpy(out+0,p->request_nonce,16);
 return 16U;
}
static inline int wire_canonical_decode_boot_enter_req(const uint8_t *in,size_t n,wire_payload_boot_enter_req_t *p) {
 if(!p || n!=16U || !in)return 0;
 memcpy(p->request_nonce,in+0,16);
 return wire_schema_valid_boot_enter_req(p);
}
static inline size_t wire_schema_encode_boot_enter_req(uint8_t *out,size_t cap,const wire_payload_boot_enter_req_t *p) {
 uint8_t canonical[16]; size_t result=0;
 if(!wire_schema_valid_boot_enter_req(p))return 0;
 (void)wire_canonical_encode_boot_enter_req(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(249,canonical,16,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_boot_enter_req(const uint8_t *in,size_t n,wire_payload_boot_enter_req_t *p) {
 uint8_t canonical[16]; size_t result=0;
 if(!wire_pb_decode(249,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_boot_enter_req(canonical,result,p);
}
#define WIRE_KIND_BOOT_ENTER_ACK 250U
#define WIRE_PAYLOAD_BOOT_ENTER_ACK_BYTES 20U
#define WIRE_CANONICAL_BOOT_ENTER_ACK_BYTES 17U
typedef struct {
 uint8_t request_nonce[16];
 uint8_t status;
} wire_payload_boot_enter_ack_t;
static inline int wire_schema_valid_boot_enter_ack(const wire_payload_boot_enter_ack_t *p) {
 if(!p)return 0;
 if(p->status!=0U)return 0;
 return 1;
}
static inline size_t wire_canonical_encode_boot_enter_ack(uint8_t *out,size_t cap,const wire_payload_boot_enter_ack_t *p) {
 if(!out || cap<17U || !wire_schema_valid_boot_enter_ack(p))return 0;
 memcpy(out+0,p->request_nonce,16);
 out[16]=p->status;
 return 17U;
}
static inline int wire_canonical_decode_boot_enter_ack(const uint8_t *in,size_t n,wire_payload_boot_enter_ack_t *p) {
 if(!p || n!=17U || !in)return 0;
 memcpy(p->request_nonce,in+0,16);
 p->status=in[16];
 return wire_schema_valid_boot_enter_ack(p);
}
static inline size_t wire_schema_encode_boot_enter_ack(uint8_t *out,size_t cap,const wire_payload_boot_enter_ack_t *p) {
 uint8_t canonical[17]; size_t result=0;
 if(!wire_schema_valid_boot_enter_ack(p))return 0;
 (void)wire_canonical_encode_boot_enter_ack(canonical,sizeof(canonical),p);
 if(!wire_pb_encode(250,canonical,17,out,cap,&result))return 0;
 return result;
}
static inline int wire_schema_decode_boot_enter_ack(const uint8_t *in,size_t n,wire_payload_boot_enter_ack_t *p) {
 uint8_t canonical[17]; size_t result=0;
 if(!wire_pb_decode(250,in,n,canonical,sizeof(canonical),&result))return 0;
 return wire_canonical_decode_boot_enter_ack(canonical,result,p);
}
static inline uint16_t wire_schema_payload_size(uint8_t kind) { switch(kind) {
 case WIRE_KIND_HELLO: return WIRE_PAYLOAD_HELLO_BYTES;
 case WIRE_KIND_LOCALIZATION: return WIRE_PAYLOAD_LOCALIZATION_BYTES;
 case WIRE_KIND_HEADING_FUSION: return WIRE_PAYLOAD_HEADING_FUSION_BYTES;
 case WIRE_KIND_WHEEL: return WIRE_PAYLOAD_WHEEL_BYTES;
 case WIRE_KIND_NAV_DIAG: return WIRE_PAYLOAD_NAV_DIAG_BYTES;
 case WIRE_KIND_RUNTIME_DIAG: return WIRE_PAYLOAD_RUNTIME_DIAG_BYTES;
 case WIRE_KIND_F9P_DIAG: return WIRE_PAYLOAD_F9P_DIAG_BYTES;
 case WIRE_KIND_RTK_DIAG: return WIRE_PAYLOAD_RTK_DIAG_BYTES;
 case WIRE_KIND_DUAL_GNSS: return WIRE_PAYLOAD_DUAL_GNSS_BYTES;
 case WIRE_KIND_TIME_DIAG: return WIRE_PAYLOAD_TIME_DIAG_BYTES;
 case WIRE_KIND_POSE: return WIRE_PAYLOAD_POSE_BYTES;
 case WIRE_KIND_CLOCK_REF: return WIRE_PAYLOAD_CLOCK_REF_BYTES;
 case WIRE_KIND_TIMED_STATE: return WIRE_PAYLOAD_TIMED_STATE_BYTES;
 case WIRE_KIND_GNSS_CONFIG_AUDIT: return WIRE_PAYLOAD_GNSS_CONFIG_AUDIT_BYTES;
 case WIRE_KIND_HEADING_DIAG: return WIRE_PAYLOAD_HEADING_DIAG_BYTES;
 case WIRE_KIND_PROBE_REQ: return WIRE_PAYLOAD_PROBE_REQ_BYTES;
 case WIRE_KIND_PROBE_REPLY: return WIRE_PAYLOAD_PROBE_REPLY_BYTES;
 case WIRE_KIND_COARSE_UTC_SEED: return WIRE_PAYLOAD_COARSE_UTC_SEED_BYTES;
 case WIRE_KIND_GNSS_RELAY_OPEN: return WIRE_PAYLOAD_GNSS_RELAY_OPEN_BYTES;
 case WIRE_KIND_GNSS_RTCM_FRAGMENT: return WIRE_PAYLOAD_GNSS_RTCM_FRAGMENT_BYTES;
 case WIRE_KIND_GNSS_RELAY_ACK: return WIRE_PAYLOAD_GNSS_RELAY_ACK_BYTES;
 case WIRE_KIND_GNSS_GGA: return WIRE_PAYLOAD_GNSS_GGA_BYTES;
 case WIRE_KIND_GNSS_RELAY_STATUS: return WIRE_PAYLOAD_GNSS_RELAY_STATUS_BYTES;
 case WIRE_KIND_GNSS_RELAY_CLOSE: return WIRE_PAYLOAD_GNSS_RELAY_CLOSE_BYTES;
 case WIRE_KIND_GNSS_PVT: return WIRE_PAYLOAD_GNSS_PVT_BYTES;
 case WIRE_KIND_RAW_IMU: return WIRE_PAYLOAD_RAW_IMU_BYTES;
 case WIRE_KIND_RAW_WHEEL: return WIRE_PAYLOAD_RAW_WHEEL_BYTES;
 case WIRE_KIND_RAW_MAG: return WIRE_PAYLOAD_RAW_MAG_BYTES;
 case WIRE_KIND_BOOT_ENTER_REQ: return WIRE_PAYLOAD_BOOT_ENTER_REQ_BYTES;
 case WIRE_KIND_BOOT_ENTER_ACK: return WIRE_PAYLOAD_BOOT_ENTER_ACK_BYTES;
 default:return UINT16_MAX; } }
#endif

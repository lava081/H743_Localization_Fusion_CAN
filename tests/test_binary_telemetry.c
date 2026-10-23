#include "telemetry_v3.h"
#include "wire_session.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
int main(void)
{
  uint8_t bytes[768];wire_payload_localization_t loc,read;
  FusionPose_t p={.timestamp_ms=UINT32_MAX,.mode=FUSION_MODE_IMU_WHEEL};
  telemetry_v3_localization(&loc,&p,NAN,0,NAN);
  assert(isnan(loc.lat)&&isnan(loc.x)&&isnan(loc.heading)&&isnan(loc.speed));
  size_t n=wire_schema_encode_localization(bytes,sizeof(bytes),&loc);
  assert(n && n<=WIRE_PAYLOAD_LOCALIZATION_BYTES);
  uint8_t canonical[WIRE_CANONICAL_LOCALIZATION_BYTES];
  assert(wire_canonical_encode_localization(canonical,sizeof(canonical),&loc)==sizeof(canonical));
  assert(wire_v3_read_u64(canonical+4)==UINT64_C(0x7ff8000000000000));
  assert(wire_schema_decode_localization(bytes,n,&read));
  p.heading_valid=1;
  telemetry_v3_localization(&loc,&p,NAN,0,12.0F);assert(isnan(loc.fused_heading));
  p.heading_valid=0;
  p.estimate_flags=31;p.latitude=31.1234567890123;p.longitude=-121.987654321;
  p.altitude=2.3F;p.local_east_m=12.12345F;p.local_north_m=-1.2F;
  p.vehicle_speed_mps=-3.14159F;p.yaw=-0.5F;p.position_accuracy=0.0312345F;
  telemetry_v3_localization(&loc,&p,48.12345F,1,65.4321F);
  assert(loc.speed<0 && loc.heading>300 && !loc.valid);
  n=wire_schema_encode_localization(bytes,sizeof(bytes),&loc);assert(n && n<=WIRE_PAYLOAD_LOCALIZATION_BYTES);
  assert(wire_schema_decode_localization(bytes,n,&read));
  assert(read.lat==p.latitude && read.x==p.local_east_m && read.speed==p.vehicle_speed_mps);
  assert(!wire_schema_decode_localization(bytes,n-1,&read));
  loc.valid=2;assert(!wire_schema_encode_localization(bytes,sizeof(bytes),&loc));loc.valid=0;
  loc.lat=INFINITY;assert(!wire_schema_encode_localization(bytes,sizeof(bytes),&loc));
  assert(telemetry_v3_heading_source("IMU_MANUAL_COARSE")==9);
  assert(telemetry_v3_heading_source("unknown")==UINT8_MAX);
  pps_time_snapshot_t time={.ts=42,.age_ms=UINT32_MAX};wire_payload_time_diag_t t;
  telemetry_v3_time(&t,&time);assert(!t.utc_valid&&!t.timer_ready&&!t.pps_fresh);
  assert(wire_schema_encode_time_diag(bytes,sizeof(bytes),&t)>0);
  fusion_nav_diag_t d={.position_source=FUSION_POSITION_DR,.continuous=1,.origin_valid=1,
    .dr_age_ms=123,.aiding_age_ms=456,.origin_latitude_deg=31.1,.origin_longitude_deg=-120.2,
    .position_corrections=17,.heading_aid_age_ms=99,.manual_heading_error_deg=5.0F};
  fusion_frame_t f={0};WheelSpeedData w={.valid=1,.timestamp_ms=UINT32_MAX-2U};
  yb_mra02_stats_t stats={.checksum_error_count=33,.timeout_count=44};wire_payload_nav_diag_t nav;
  telemetry_v3_navigation(&nav,4,&d,&f,&w,&p,&stats,0);
  assert(nav.wheel_age==7 && nav.imu_age==UINT32_MAX && nav.imu_crc==33 && nav.imu_timeout==44);
  assert(nav.source==2 && nav.continuous && !nav.accuracy_current && nav.corrections==17);
  assert(nav.origin_lat==d.origin_latitude_deg && nav.manual_yaw_err==5.0F);
  assert(wire_schema_encode_nav_diag(bytes,sizeof(bytes),&nav)>0);
  wire_session_t session;uint8_t boot[16]={1};wire_session_init(&session,boot,1);
  wire_v3_header_t h=wire_session_header(&session,2,UINT64_C(0x123456789));
  assert(h.attempt_sequence==0 && h.clock_us==UINT64_C(0x123456789));
  assert(wire_session_header(&session,2,0).attempt_sequence==1);
  assert(wire_session_header(&session,3,0).attempt_sequence==0);
  session.sequence[2]=UINT32_MAX;
  assert(wire_session_header(&session,2,0).attempt_sequence==UINT32_MAX);
  assert(wire_session_header(&session,2,0).attempt_sequence==0);
  wire_v3_frame_t req={.header={.kind=WIRE_KIND_PROBE_REQ,.attempt_sequence=UINT32_MAX}};
  req.header.boot_id[0]=77;wire_payload_probe_reply_t reply;
  assert(!wire_session_probe(&session,&req,UINT32_MAX-10,1234567,&reply));
  wire_session_tx_completed(&session,WIRE_KIND_CLOCK_REF);
  assert(session.barrier_pending); /* CLOCK_REF before HELLO is insufficient. */
  wire_session_tx_completed(&session,WIRE_KIND_HELLO);
  assert(session.barrier_pending);
  wire_session_tx_completed(&session,WIRE_KIND_CLOCK_REF);
  assert(!session.barrier_pending);
  assert(wire_session_probe(&session,&req,UINT32_MAX-10,1234567,&reply));
  assert(reply.m2_tick_us==1234567 && reply.echo_nonce[0]==77 && reply.m3_delta_us==0);
  wire_v3_header_t rh=wire_session_reply_header(&session,UINT32_MAX);
  assert(rh.attempt_sequence==UINT32_MAX && session.sequence[WIRE_KIND_PROBE_REPLY]==1);
  req.header.attempt_sequence=0;
  assert(!wire_session_probe(&session,&req,100,1234568,&reply));
  assert(wire_session_probe(&session,&req,500,1234569,&reply));
  assert(!wire_session_probe(&session,&req,1000,1234570,&reply)); /* duplicate */
  req.header.attempt_sequence=1;req.payload_length=1;
  assert(!wire_session_probe(&session,&req,1000,1234570,&reply));
  req.payload_length=0;req.header.kind=WIRE_KIND_LOCALIZATION;
  assert(!wire_session_probe(&session,&req,1000,1234570,&reply));
  req.header.kind=WIRE_KIND_PROBE_REQ;session.boot_valid=0;
  assert(!wire_session_probe(&session,&req,1000,1234570,&reply));
  uint8_t first_nonce[16];memcpy(first_nonce,session.boot_id,16);session.boot_valid=1;
  assert(wire_session_rotate_counter(&session,2));assert(memcmp(first_nonce,session.boot_id,16));
  assert(session.barrier_pending && !session.hello_completed);
  assert(!wire_session_probe(&session,&req,1500,1,&reply));
  wire_session_tx_completed(&session,WIRE_KIND_HELLO);
  assert(!wire_session_probe(&session,&req,1500,1,&reply));
  wire_session_tx_completed(&session,WIRE_KIND_CLOCK_REF);
  assert(wire_session_probe(&session,&req,1500,1,&reply));
  assert(wire_session_header(&session,2,0).attempt_sequence==0);
  uint8_t second_nonce[16];memcpy(second_nonce,session.boot_id,16);
  assert(wire_session_rotate_counter(&session,3));assert(memcmp(second_nonce,session.boot_id,16));
  assert(!wire_session_rotate_counter(&session,3) && !session.boot_valid);
  puts("binary telemetry: absence, precision, validity, enum, probe nonce/rate/duplicate/wrap gates passed");
  return 0;
}

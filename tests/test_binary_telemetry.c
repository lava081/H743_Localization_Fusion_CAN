#include "telemetry_v3.h"
#include "wire_session.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static uint64_t imu_test_clock(void){return 1234567;}
static void collector_raw_test(void)
{
  assert(telemetry_v3_collector_capabilities(0)==2U);
  assert(telemetry_v3_collector_capabilities(1)==3U);
  wire_payload_hello_t hello={.build="collector-test",
    .capabilities=telemetry_v3_collector_capabilities(1)},hello_read;
  uint8_t hello_bytes[WIRE_PAYLOAD_HELLO_BYTES];
  size_t hello_n=wire_schema_encode_hello(hello_bytes,sizeof(hello_bytes),&hello);
  assert(hello_n&&wire_schema_decode_hello(hello_bytes,hello_n,&hello_read));
  assert(hello_read.capabilities==3U); /* Actual wire preserves both role and DMA. */
  /* Actual parser -> raw snapshot: original axes and SI units survive without
   * a heading reference, calibration observer, wheel selection or fusion. */
  yb_mra02_context_t c;yb_mra02_context_init(&c);yb_mra02_set_clock(imu_test_clock);
  int16_t counts[9]={1000,-2000,3000,-4000,5000,-6000,0,0,0};
  uint8_t frame[23]={0x7e,0x23,23,4};
  for(unsigned axis=0;axis<9;++axis){uint16_t value=(uint16_t)counts[axis];frame[4+2*axis]=(uint8_t)value;frame[5+2*axis]=(uint8_t)(value>>8);}
  for(unsigned j=0;j<22;++j)frame[22]=(uint8_t)(frame[22]+frame[j]);
  for(unsigned j=0;j<23;++j)yb_mra02_parse_byte(&c,frame[j],200);
  wire_payload_raw_imu_t decoded;
  telemetry_v3_raw_imu(&decoded,&c.sample,1,205);
  assert(decoded.raw_valid&&decoded.source_sequence==1&&decoded.received_tick_us==1234567&&decoded.receive_age_ms==5);
  assert(fabsf(decoded.accel_x_mps2-1000*(16.0F/32767.0F)*9.80665F)<1e-6F);
  assert(decoded.accel_y_mps2<0&&decoded.accel_z_mps2>0&&decoded.gyro_x_rps<0&&decoded.gyro_y_rps>0&&decoded.gyro_z_rps<0);
  yb_mra02_context_poll(&c,301);telemetry_v3_raw_imu(&decoded,&c.sample,1,301);
  assert(!decoded.raw_valid&&decoded.source_sequence==1&&decoded.received_tick_us==1234567);
  uint32_t previous_epoch=decoded.source_epoch;yb_mra02_context_init(&c);
  telemetry_v3_raw_imu(&decoded,&c.sample,1,302);assert(!decoded.raw_valid&&decoded.source_epoch!=previous_epoch&&!decoded.source_sequence);
  for(unsigned j=0;j<23;++j)yb_mra02_parse_byte(&c,frame[j],303);
  telemetry_v3_raw_imu(&decoded,&c.sample,1,303);assert(decoded.raw_valid&&decoded.source_sequence==1);
  yb_mra02_set_clock(NULL);
  imu_sample_t imu={.raw_timestamp_ms=UINT32_MAX-5U,.source_epoch=7,
    .raw_sequence=UINT64_C(9007199254740993),.raw_receive_tick_us=333333,
    .raw_receive_time_valid=1,.state=SENSOR_ONLINE,.raw_valid=true,
    .accel_mps2={1,-2,9.8F},.gyro_rps={-.1F,.2F,-.3F}};
  uint8_t bytes[256];wire_payload_raw_imu_t i,r;
  telemetry_v3_raw_imu(&i,&imu,5,4);assert(i.raw_valid&&i.receive_age_ms==10);
  assert(i.gyro_z_rps==imu.gyro_rps[2]&&i.accel_y_mps2==imu.accel_mps2[1]);
  size_t n=wire_schema_encode_raw_imu(bytes,sizeof(bytes),&i);
  assert(n&&wire_schema_decode_raw_imu(bytes,n,&r)&&r.source_sequence==imu.raw_sequence);
  telemetry_v3_raw_imu(&r,&imu,5,14);
  assert(r.source_sequence==i.source_sequence&&r.received_tick_us==i.received_tick_us&&r.receive_age_ms==20);
  telemetry_v3_raw_imu(&r,&imu,5,100);assert(!r.raw_valid&&r.source_sequence==i.source_sequence);
  imu.source_epoch++;imu.raw_sequence=0;imu.raw_valid=false;imu.raw_receive_time_valid=0;
  telemetry_v3_raw_imu(&r,&imu,5,101);
  assert(r.source_epoch==8&&!r.raw_valid&&!r.receive_time_valid&&r.receive_age_ms==UINT32_MAX&&isnan(r.accel_x_mps2));
  assert(wire_schema_encode_raw_imu(bytes,sizeof(bytes),&r));
  imu.raw_sequence=1;imu.raw_timestamp_ms=102;imu.raw_valid=true;imu.raw_receive_time_valid=1;
  telemetry_v3_raw_imu(&r,&imu,5,102);assert(r.raw_valid&&r.source_sequence==1&&r.source_epoch==8);

  PhysicalWheelSpeed wheel={.timestamp_ms=UINT32_MAX-5U,.wheel_fl_mps=-2,.wheel_fr_mps=-3,
    .wheel_valid_fl=1,.wheel_valid_fr=1,.age_ms_fl=4,.age_ms_fr=7,
    .pulse_count_fl=UINT32_MAX,.pulse_count_fr=123,.receive_time_valid=1,
    .timing={.source_id=30,.source_epoch=9,.source_sequence=UINT64_C(9007199254740995),
      .receive_tick_us=10000,.interval_start_tick_us=5000,.interval_end_tick_us=9000,.event_time_valid=1}};
  wire_payload_raw_wheel_t w,z;
  telemetry_v3_raw_wheel(&w,&wheel,5,4);
  assert(w.left_valid&&w.right_valid&&w.receive_age_ms==10&&w.left_mps==-2&&w.right_mps==-3);
  assert(w.left_pulse_count==UINT32_MAX&&w.right_pulse_count==123&&w.left_age_ms==4);
  n=wire_schema_encode_raw_wheel(bytes,sizeof(bytes),&w);
  assert(n&&wire_schema_decode_raw_wheel(bytes,n,&z)&&z.source_sequence==wheel.timing.source_sequence);
  assert(z.interval_end_tick_us==9000&&z.event_time_valid&&z.receive_time_valid);
  telemetry_v3_raw_wheel(&z,&wheel,5,15);
  assert(!z.left_valid&&!z.right_valid&&!z.event_time_valid&&z.source_sequence==w.source_sequence);
  assert(z.received_tick_us==w.received_tick_us&&z.receive_age_ms==21);
  wheel.age_ms_fl=995;telemetry_v3_raw_wheel(&z,&wheel,5,4);
  assert(!z.left_valid&&z.right_valid); /* Age added once, independently per wheel. */
  wheel.timing.source_sequence=0;wheel.timing.source_epoch=10;wheel.receive_time_valid=0;
  telemetry_v3_raw_wheel(&z,&wheel,6,16);
  assert(!z.left_valid&&!z.receive_time_valid&&z.receive_age_ms==UINT32_MAX&&isnan(z.left_mps));
  assert(wire_schema_encode_raw_wheel(bytes,sizeof(bytes),&z));
  /* Protocol maxima reserve bounded storage for all full-width identities. */
  r.counter_epoch=r.source_epoch=r.receive_age_ms=UINT32_MAX;
  r.source_sequence=r.received_tick_us=UINT64_MAX;
  n=wire_schema_encode_raw_imu(bytes,sizeof(bytes),&r);assert(n==WIRE_PAYLOAD_RAW_IMU_BYTES&&n==76);
  z.counter_epoch=z.source_epoch=z.receive_age_ms=UINT32_MAX;
  z.source_sequence=z.received_tick_us=z.interval_start_tick_us=z.interval_end_tick_us=UINT64_MAX;
  z.left_pulse_count=z.right_pulse_count=z.left_age_ms=z.right_age_ms=UINT32_MAX;
  n=wire_schema_encode_raw_wheel(bytes,sizeof(bytes),&z);assert(n==WIRE_PAYLOAD_RAW_WHEEL_BYTES&&n==112);
}
static void gnss_raw_test(void)
{
  gnss_sample_t s={.timestamp_ms=UINT32_MAX-100,.source_epoch=3,.source_sequence=UINT64_C(9007199254740993),
    .itow_ms=604799000,.receive_tick_us=123456,.receive_time_valid=1,.state=SENSOR_ONLINE,
    .latitude_deg=31.23,.longitude_deg=121.47,.ellipsoid_height_m=123.456,.height_m=99,
    .velocity_north_mps=-3,.velocity_east_mps=4,.velocity_down_mps=-0.5F,.velocity_vector_valid=1,
    .horizontal_accuracy_m=.02F,.vertical_accuracy_m=.04F,.velocity_accuracy_mps=.1F};
  zed_f9p_stats_t d={.pvt_valid=1,.gnss_fix_ok=1,.diff_soln=1,.rtk_state=3,.fix_type=3,.num_sv=20};
  wire_payload_gnss_pvt_t v,r;uint8_t b[WIRE_PAYLOAD_GNSS_PVT_BYTES];
  telemetry_v3_gnss_pvt(&v,&s,&d,10,7,49);
  assert(v.position_valid&&v.velocity_valid&&v.receive_age_ms==150&&v.velocity_up_mps==.5F);
  assert(v.ellipsoid_height_m==123.456&&v.source_sequence==s.source_sequence&&v.counter_epoch==7);
  size_t n=wire_schema_encode_gnss_pvt(b,sizeof(b),&v);assert(n&&wire_schema_decode_gnss_pvt(b,n,&r));
  assert(r.source_sequence==s.source_sequence&&r.received_tick_us==123456);
  telemetry_v3_gnss_pvt(&v,&s,&d,11,7,2000);
  assert(!v.position_valid&&!v.velocity_valid&&v.source_sequence==s.source_sequence);
  d.pvt_valid=0;telemetry_v3_gnss_pvt(&v,&s,&d,10,7,49);assert(!v.position_valid);
  s.source_epoch=4;s.source_sequence=0;s.receive_time_valid=0;
  telemetry_v3_gnss_pvt(&v,&s,&d,10,7,50);
  assert(!v.position_valid&&!v.receive_time_valid&&v.receive_age_ms==UINT32_MAX&&isnan(v.latitude_deg));
  assert(wire_schema_encode_gnss_pvt(b,sizeof(b),&v));
  s.source_sequence=1;s.timestamp_ms=51;d.pvt_valid=1;s.receive_time_valid=1;
  telemetry_v3_gnss_pvt(&v,&s,&d,10,7,51);assert(v.position_valid&&v.source_epoch==4);
}
static void heading_diag_test(void)
{
  fusion_heading_observation_t s={.timestamp_ms=123,.source_epoch=7,.counter_epoch=3,
    .raw_timestamp_ms=120,.euler_timestamp_ms=121,.pose_sequence=UINT64_C(9007199254740993),
    .evaluation_tick_us=1000000,.raw_sequence=UINT64_C(9007199254740995),.euler_sequence=UINT64_C(9007199254740997),
    .raw_receive_tick_us=995000,.euler_receive_tick_us=996000,.evaluation_time_valid=1,
    .raw_valid=1,.euler_valid=1,.raw_receive_time_valid=1,.euler_receive_time_valid=1,.static_yaw_hold=1,
    .gyro_rps={0.001F,-0.002F,0.003F},.euler_rad={0.1F,-0.2F,0.3F},.raw_compass_rate_dps=-0.25F,
    .corrected_rate_dps=-0.1F,.propagation_step_deg=0,.raw_turn_total_deg=123456789.125,
    .corrected_turn_total_deg=-123456789.375,.observer_scale=1.01F,.observer_bias_dps=0.1F,
    .observer_updates=12,.observer_rejected=3,.observer_calibrated=1,.observer_count=16,.observer_stable_intervals=2};
  wire_payload_heading_diag_t v,r;uint8_t b[WIRE_PAYLOAD_HEADING_DIAG_BYTES],wire[220];
  telemetry_v3_heading_diag(&v,&s,1001000,3);assert(v.flags==127&&v.evaluation_age_us==1000);
  assert(v.raw_receive_age_us==6000&&v.euler_receive_age_us==5000);
  assert(v.gyro_z_rps==s.gyro_rps[2]&&v.turn_step_deg==0&&v.raw_yaw_rate_dps==-0.25F);
  size_t n=wire_schema_encode_heading_diag(b,sizeof(b),&v);assert(n&&wire_schema_decode_heading_diag(b,n,&r));
  assert(r.raw_sequence==s.raw_sequence&&r.pose_sequence==s.pose_sequence&&r.raw_turn_deg==s.raw_turn_total_deg);
  assert(r.applied_turn_deg==s.corrected_turn_total_deg&&r.cal_scale==s.observer_scale);
  telemetry_v3_heading_diag(&v,&s,1001000,4);assert((v.flags&25U)==0&&v.raw_receive_age_us==UINT32_MAX);
  telemetry_v3_heading_diag(&v,&s,900000,3);assert((v.flags&25U)==0&&v.evaluation_age_us==UINT32_MAX);
  telemetry_v3_heading_diag(&v,&s,UINT64_C(5000000000),3);assert((v.flags&25U)==0);
  s.raw_valid=0;telemetry_v3_heading_diag(&v,&s,1001000,3);assert(!(v.flags&2U)&&v.gyro_z_rps==0.003F);
  s.raw_sequence=s.euler_sequence=0;telemetry_v3_heading_diag(&v,&s,1001000,3);
  assert(isnan(v.gyro_x_rps)&&isnan(v.roll_rad));assert(wire_schema_encode_heading_diag(b,sizeof(b),&v));
  /* Public maximum: full-width scalar identities and counters, same124B canonical view. */
  v.ts=v.raw_ts=v.euler_ts=v.counter_epoch=v.evaluation_age_us=v.imu_source_epoch=UINT32_MAX;
  v.raw_receive_age_us=v.euler_receive_age_us=v.cal_updates=v.cal_rejected=UINT32_MAX;
  v.pose_sequence=v.raw_sequence=v.euler_sequence=UINT64_MAX;v.flags=UINT16_MAX;
  v.cal_window_count=v.cal_stable_intervals=UINT8_MAX;
  n=wire_schema_encode_heading_diag(b,sizeof(b),&v);assert(n==184);
  wire_v3_header_t h={.kind=WIRE_KIND_HEADING_DIAG,.attempt_sequence=UINT32_MAX,.clock_us=UINT64_MAX};
  memset(h.boot_id,0xff,sizeof(h.boot_id));assert(wire_v3_encode(wire,sizeof(wire),&h,b,n)==220);
  v.roll_rad=INFINITY;assert(!wire_schema_encode_heading_diag(b,sizeof(b),&v));
  printf("heading diag:28required fields,maxPB184/maxwire220,epoch/age/NaN/static-hold/cumulative64 passed\n");
}
int main(void)
{
  collector_raw_test();
  gnss_raw_test();
  heading_diag_test();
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

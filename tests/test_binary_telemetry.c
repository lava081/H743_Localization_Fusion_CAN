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
int main(void)
{
  collector_raw_test();
  gnss_raw_test();
  uint8_t bytes[WIRE_PAYLOAD_TIME_DIAG_BYTES];
  pps_time_snapshot_t time={.ts=42,.age_ms=UINT32_MAX};
  wire_payload_time_diag_t report;
  telemetry_v3_time(&report,&time);
  assert(!report.utc_valid&&!report.timer_ready&&!report.pps_fresh);
  assert(wire_schema_encode_time_diag(bytes,sizeof(bytes),&report)>0);
  puts("raw telemetry: original SI axes, identity, age, invalidation and bounded protobuf passed");
  return 0;
}

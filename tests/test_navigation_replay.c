/* Integration replay: only physical acquisition and the unused chassis CAN
 * accessor are replaced. UBX/IMU parsing, wheel selection, navigation, pose
 * publication and the deployed text formatter are all production code. */
#include "zed_f9p.h"
#include "yb_mra02.h"
#include "wheel_speed_manager.h"
#include "chassis_can.h"
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "localization_text.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846
#define ORIGIN_LAT 31.0
#define ORIGIN_LON 121.0
#define SPEED_MPS 2.0F
static wheel_sample_t can_sample;
static PhysicalWheelSpeed physical;
static uint32_t now_ms;
static unsigned checked_poses, checked_lines;
static int emit_fixtures;
uint32_t host_irq_mask;
uint32_t HAL_GetTick(void) { return now_ms; }
const wheel_sample_t *chassis_can_latest(void) { return &can_sample; }

static void put32(uint8_t *p, uint32_t value)
{
  for (unsigned i = 0; i < 4U; i++) p[i] = (uint8_t)(value >> (8U * i));
}
static void put_float(uint8_t *p, float value)
{
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  put32(p, bits);
}
static void ubx_frame(f9p_id_t receiver, uint8_t msg, const uint8_t *payload,
                       uint16_t size, bool checksum_ok)
{
  uint8_t ca = 0U, cb = 0U;
  uint8_t header[4] = {1U, msg, (uint8_t)size, (uint8_t)(size >> 8)};
  zed_f9p_rx_byte(receiver, 0xb5U, now_ms);
  zed_f9p_rx_byte(receiver, 0x62U, now_ms);
  for (unsigned i = 0; i < sizeof(header); i++) {
    ca += header[i]; cb += ca;
    zed_f9p_rx_byte(receiver, header[i], now_ms);
  }
  for (unsigned i = 0; i < size; i++) {
    ca += payload[i]; cb += ca;
    zed_f9p_rx_byte(receiver, payload[i], now_ms);
  }
  zed_f9p_rx_byte(receiver, ca, now_ms);
  zed_f9p_rx_byte(receiver, checksum_ok ? cb : (uint8_t)(cb ^ 1U), now_ms);
}
static void imu_frame(uint8_t type, uint8_t *frame, uint8_t size)
{
  uint8_t checksum = 0U;
  frame[0] = 0x7eU; frame[1] = 0x23U; frame[2] = size; frame[3] = type;
  for (unsigned i = 0; i < (unsigned)size - 1U; i++) checksum += frame[i];
  frame[size - 1U] = checksum;
  for (unsigned i = 0; i < size; i++) yb_mra02_rx_byte(frame[i], now_ms);
}
static void input_imu(void)
{
  uint8_t raw[23] = {0}, quaternion[21] = {0}, euler[17] = {0};
  raw[8] = 0x00U; raw[9] = 0x08U; /* +1 g in body Z, zero gyro */
  put_float(quaternion + 4, cosf(0.37F * 0.5F));
  put_float(quaternion + 16, sinf(0.37F * 0.5F));
  put_float(euler + 12, 0.37F); /* arbitrary IMU yaw; dual establishes compass */
  imu_frame(0x04U, raw, sizeof(raw));
  imu_frame(0x16U, quaternion, sizeof(quaternion));
  imu_frame(0x26U, euler, sizeof(euler));
  assert(yb_mra02_latest()->euler_valid);
}
static void input_physical(float speed)
{
  physical = (PhysicalWheelSpeed){0};
  physical.timestamp_ms = now_ms;
  physical.wheel_fl_mps = physical.wheel_fr_mps = speed;
  physical.physical_vehicle_speed_mps = speed;
  physical.wheel_valid_fl = physical.wheel_valid_fr = physical.physical_valid = 1U;
}
/* Independent small-distance reference, using WGS84 curvature at 31 N. */
static void reference_wgs84(double east, double north, double *lat, double *lon)
{
  double phi = ORIGIN_LAT * PI_D / 180.0;
  double denom = 1.0 - 6.69437999014e-3 * sin(phi) * sin(phi);
  double rn = 6378137.0 / sqrt(denom);
  double rm = 6378137.0 * (1.0 - 6.69437999014e-3) / pow(denom, 1.5);
  *lat = ORIGIN_LAT + north / rm * 180.0 / PI_D;
  *lon = ORIGIN_LON + east / (rn * cos(phi)) * 180.0 / PI_D;
}
static void input_pvt(uint32_t epoch_ms, double east, double north,
                       float ve, float vn, bool valid, bool checksum_ok)
{
  uint8_t p[92] = {0};
  double lat, lon;
  reference_wgs84(east, north, &lat, &lon);
  put32(p, 100000U + epoch_ms);
  p[20] = valid ? 3U : 0U; p[21] = valid ? 0x83U : 0U; p[23] = valid ? 20U : 0U;
  put32(p + 24, (uint32_t)(int32_t)llround(lon * 1e7));
  put32(p + 28, (uint32_t)(int32_t)llround(lat * 1e7));
  put32(p + 32, 100000U); /* deliberately different ellipsoid height */
  put32(p + 36, 42250U); /* deployed alt=hMSL contract */
  put32(p + 40, 20U); put32(p + 44, 40U);
  put32(p + 48, (uint32_t)(int32_t)lroundf(vn * 1000.0F));
  put32(p + 52, (uint32_t)(int32_t)lroundf(ve * 1000.0F));
  put32(p + 60, (uint32_t)lroundf(hypotf(ve, vn) * 1000.0F));
  put32(p + 68, 10U);
  ubx_frame(F9P_A, 7U, p, sizeof(p), checksum_ok);
}
static void input_heading(float heading_deg, bool valid)
{
  uint8_t p[64] = {0};
  /* Generate sensor baseline direction for the deployed mounting. Tests
   * below still assert vehicle trajectories in all four compass directions. */
  float relative = heading_deg-1.0e-5F*ZED_F9P_VEHICLE_HEADING_OFFSET_1E5DEG;
  while(relative<0.0F)relative+=360.0F;
  while(relative>=360.0F)relative-=360.0F;
  p[0] = 1U;
  put32(p + 4, 100000U + now_ms);
  put32(p + 8, (uint32_t)(int32_t)lroundf(300.0F * cosf(relative * (float)PI_D / 180.0F)));
  put32(p + 12, (uint32_t)(int32_t)lroundf(300.0F * sinf(relative * (float)PI_D / 180.0F)));
  put32(p + 20, 300U);
  put32(p + 24, (uint32_t)(int32_t)lroundf(relative * 100000.0F));
  put32(p + 52, 10000U);
  put32(p + 60, valid ? 0x137U : 0U);
  ubx_frame(F9P_B, 0x3cU, p, sizeof(p), true);
}
static void check_serialized(const FusionPose_t *p, bool fixture)
{
  char line[768];
  float dual, fused;
  uint8_t dual_valid;
  fusion_heading_diag(NULL, &dual, &dual_valid, NULL, NULL, NULL, &fused, NULL);
  int size = localization_text_format(line, sizeof(line), p, dual, dual_valid, fused);
  assert(size > 0 && (size_t)size == strlen(line));
  assert(strncmp(line, "LOCALIZATION,", 13U) == 0);
  assert(line[size - 2] == '\r' && line[size - 1] == '\n');
  unsigned fields = 0U;
  for (const char *c = line; *c; c++) if (*c == ',') fields++;
  assert(fields == 23U); /* exact deployed host schema */
  assert(strstr(line, ",coord=ENU,") != NULL);
  if (p->absolute_position_valid) {
    const char *lat_start = strstr(line, ",lat=");
    char *lat_end;
    assert(lat_start != NULL);
    double latitude = strtod(lat_start + 5U, &lat_end);
    assert(lat_end != lat_start + 5U && *lat_end == ',');
    assert(fabs(latitude - ORIGIN_LAT) < 0.01);
    assert(strstr(line, ",alt=42.250,") != NULL);
    assert(strstr(line, ",absolute_position_valid=1,") != NULL);
  } else {
    if(p->estimate_flags&FUSION_ESTIMATE_GEODETIC) {
      assert(strstr(line, ",lat=,lon=,")==NULL);
      assert(strstr(line, ",alt=42.250,")!=NULL);
    } else assert(strstr(line, ",lat=,lon=,") != NULL);
    assert(strstr(line, ",absolute_position_valid=0,") != NULL);
  }
  if (p->position_valid) assert(strstr(line, ",valid=1,") != NULL);
  else assert(strstr(line, ",valid=0,") != NULL);
  if (!p->speed_valid && !(p->estimate_flags&FUSION_ESTIMATE_SPEED)) assert(strstr(line, ",speed=,") != NULL);
  if (!p->heading_valid && !(p->estimate_flags&FUSION_ESTIMATE_HEADING)) assert(strstr(line, ",heading=,") != NULL);
  if (p->speed_valid && p->vehicle_speed_mps < 0.0F) assert(strstr(line, ",speed=-2.000,") != NULL);
  if (fixture && emit_fixtures) fputs(line, stdout);
  checked_lines++;
}
static FusionPose_t release(bool live_motion, float speed, bool fixture)
{
  WheelSpeedData wheels;
  FusionPose_t p;
  if (live_motion) { input_imu(); input_physical(speed); }
  yb_mra02_poll(now_ms);
  zed_f9p_poll(now_ms);
  const gnss_sample_t *g = zed_f9p_latest(F9P_A);
  const imu_sample_t *i = yb_mra02_latest();
  WheelSpeedManager_SetSlipContext(g->ground_speed_mps, g->ground_speed_valid,
                                  i->gyro_rps[2], i->raw_valid);
  WheelSpeedManager_Update(now_ms, &physical, &can_sample);
  WheelSpeedManager_GetLatest(&wheels);
  fusion_pipeline_set_wheel_speed(&wheels);
  fusion_pipeline_step_100hz(now_ms);
  assert(Fusion_GetPose(&p));
  assert(isfinite(p.local_east_m) && isfinite(p.local_north_m));
  assert(p.timestamp_ms == now_ms);
  check_serialized(&p, fixture);
  checked_poses++;
  return p;
}
static void reset_stack(void)
{
  can_sample = (wheel_sample_t){0};
  physical = (PhysicalWheelSpeed){0};
  zed_f9p_init(); yb_mra02_init(); WheelSpeedManager_Init(); fusion_pipeline_init();
}
static void replay_direction(unsigned case_no, float heading, float speed)
{
  const uint32_t base = case_no * 20000U;
  float rad = heading * (float)PI_D / 180.0F;
  float ve = speed * sinf(rad), vn = speed * cosf(rad);
  FusionPose_t pose = {0}, outage_start, outage_end;
  reset_stack();
  /* Normal operation: genuine GNSS navigation epochs every 100 ms, IMU/wheels
   * every 10 ms. No navigation state is injected directly. */
  for (uint32_t t = 0U; t <= 1000U; t += 10U) {
    now_ms = base + t;
    if (t % 100U == 0U) {
      input_pvt(now_ms, ve * t * 0.001, vn * t * 0.001, ve, vn, true, true);
      input_heading(heading, true);
    }
    pose = release(true, speed, t % 50U == 0U);
    assert(pose.position_valid && pose.absolute_position_valid && pose.heading_valid);
    assert(pose.mode == FUSION_MODE_FULL);
    assert(pose.wheel_source == WHEEL_SOURCE_PHYSICAL);
    assert(fabsf(pose.velocity_x - ve) < 1e-5F && fabsf(pose.velocity_y - vn) < 1e-5F);
  }
  assert(fabsf(pose.local_east_m - ve) < 0.03F && fabsf(pose.local_north_m - vn) < 0.03F);
  assert(zed_f9p_stats(F9P_A)->nav_pvt_frames == 11U);
  assert(zed_f9p_stats(F9P_B)->nav_relposned_frames == 11U);
  assert(yb_mra02_stats()->euler_frame_count == 101U);
  /* Explicit loss of fix revokes validity on arrival, before timeout. */
  now_ms = base + 1010U;
  input_pvt(now_ms, ve * 1.01, vn * 1.01, ve, vn, false, true);
  input_heading(heading, false);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_ERROR);
  assert(!zed_f9p_heading_is_fresh(F9P_B, now_ms));
  outage_start = release(true, speed, true);
  assert(outage_start.position_valid && !outage_start.absolute_position_valid);
  assert(outage_start.mode == FUSION_MODE_IMU_WHEEL);
  assert(fusion_navigation_diag()->dr_active);
  /* Full five-second outage, including an apparently valid corrupted UBX fix. */
  for (uint32_t t = 1020U; t <= 6010U; t += 10U) {
    now_ms = base + t;
    if (t == 3000U) input_pvt(now_ms, 900.0, 900.0, ve, vn, true, false);
    pose = release(true, speed, t % 50U == 0U);
    assert(pose.position_valid && !pose.absolute_position_valid && pose.heading_valid);
    assert(pose.speed_valid && pose.velocity_vector_valid && pose.mode == FUSION_MODE_IMU_WHEEL);
    assert(fusion_navigation_diag()->dr_active && fusion_navigation_diag()->continuous);
  }
  outage_end = pose;
  assert(fabsf(outage_end.local_east_m - outage_start.local_east_m - 5.0F * ve) < 0.003F);
  assert(fabsf(outage_end.local_north_m - outage_start.local_north_m - 5.0F * vn) < 0.003F);
  assert(fabsf(outage_end.wheel_distance_m - outage_start.wheel_distance_m - 10.0F) < 0.003F);
  assert(zed_f9p_stats(F9P_A)->checksum_errors == 1U);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_TIMEOUT);
  assert(!zed_f9p_heading_is_fresh(F9P_B, now_ms));
  /* Three distinct valid epochs recover absolute position. Replayed first
   * epoch in between must not count as an extra confirmation. */
  for (uint32_t t = 6020U; t <= 6220U; t += 10U) {
    now_ms = base + t;
    if (t == 6020U || t == 6120U || t == 6220U) {
      input_pvt(now_ms, ve * t * 0.001, vn * t * 0.001, ve, vn, true, true);
      input_heading(heading, true);
    }
    if (t == 6030U) input_pvt(base + 6020U, ve * 6.02, vn * 6.02, ve, vn, true, true);
    pose = release(true, speed, t % 50U == 0U || t == 6020U || t == 6120U || t == 6220U);
    if (t < 6220U) {
      assert(!pose.absolute_position_valid && pose.position_valid);
      assert(fusion_navigation_diag()->recovery_count == (t < 6120U ? 1U : 2U));
    }
  }
  assert(pose.absolute_position_valid && pose.position_valid && pose.mode == FUSION_MODE_FULL);
  assert(fusion_navigation_diag()->recovery_count == 0U);
  assert(zed_f9p_stats(F9P_A)->duplicate_epochs == 1U);
  assert(fabsf(pose.local_east_m - ve * 6.22F) < 0.03F);
  assert(fabsf(pose.local_north_m - vn * 6.22F) < 0.03F);
  assert(fabsf(pose.altitude - 42.25F) < 0.001F);
  /* All streams stop. Do not keep a prediction alive using stale snapshots. */
  float frozen_east = 0.0F, frozen_north = 0.0F;
  for (uint32_t t = 6230U; t <= 8000U; t += 10U) {
    now_ms = base + t;
    pose = release(false, speed, t % 50U == 0U);
    if (t == 6400U) { frozen_east = pose.local_east_m; frozen_north = pose.local_north_m; }
    if (t > 6400U) {
      assert(pose.local_east_m == frozen_east && pose.local_north_m == frozen_north);
    }
  }
  assert(pose.mode == FUSION_MODE_NO_SENSORS);
  assert(!pose.position_valid && !pose.absolute_position_valid && !pose.heading_valid);
  assert(!pose.speed_valid && !pose.velocity_vector_valid && !pose.wheel_valid && !pose.attitude_valid);
  assert(zed_f9p_latest(F9P_A)->state == SENSOR_TIMEOUT);
  assert(yb_mra02_latest()->state == SENSOR_TIMEOUT);
  assert(!fusion_navigation_diag()->continuous);
}
static void replay_cold_start_without_gnss(void)
{
  reset_stack();
  for (uint32_t t = 0U; t <= 2000U; t += 10U) {
    now_ms = 100000U + t;
    FusionPose_t p = release(true, SPEED_MPS, t % 50U == 0U);
    assert(p.mode == FUSION_MODE_IMU_WHEEL && p.attitude_valid && p.speed_valid);
    assert(!p.position_valid && !p.absolute_position_valid && p.heading_valid);
    assert(p.velocity_vector_valid && !fusion_navigation_diag()->origin_valid);
  }
}
static void replay_gnss_velocity_without_wheels(void)
{
  reset_stack();
  now_ms = 120000U;
  input_pvt(now_ms, 0.0, 0.0, -2.0F, 0.0F, true, true);
  input_heading(90.0F, true);
  FusionPose_t p = release(false, 0.0F, true);
  assert(p.mode == FUSION_MODE_GNSS_ONLY && p.position_valid && p.absolute_position_valid);
  assert(!p.wheel_valid && !p.attitude_valid && p.heading_valid);
  assert(p.velocity_vector_valid && p.speed_valid);
  assert(fabsf(p.velocity_x + 2.0F) < 1e-5F && fabsf(p.velocity_y) < 1e-5F);
  assert(fabsf(p.vehicle_speed_mps + 2.0F) < 1e-5F);
  /* Ground speed alone cannot establish signed vehicle speed without heading. */
  now_ms += 10U;
  zed_f9p_reset_stream(F9P_B);
  input_pvt(now_ms, -0.02, 0.0, -2.0F, 0.0F, true, true);
  p = release(false, 0.0F, true);
  assert(p.velocity_vector_valid && !p.heading_valid && !p.speed_valid);
}
static void replay_stationary_initial_heading_and_weak_fix(void)
{
  for(unsigned weak=0;weak<2;++weak) {
    reset_stack();now_ms=130000U+weak*10000U;
    input_pvt(now_ms,0,0,0,0,weak==0,true);
    FusionPose_t p=release(true,0,false);
    assert(p.heading_valid && p.speed_valid && fabsf(p.vehicle_speed_mps)<1e-6F);
    assert(fusion_navigation_diag()->heading_alignment_source==3U);
    assert(p.estimate_flags==31U);
    assert(p.absolute_position_valid==(weak==0));
    char line[512];assert(localization_text_format(line,sizeof(line),&p,0,0,p.yaw*180.0F/(float)PI_D)>0);
    const char *keys[]={",lat=",",lon=",",x=",",y=",",alt=",",heading=",",speed=",",accuracy=",",fused_heading="};
    for(unsigned k=0;k<sizeof(keys)/sizeof(keys[0]);++k) {
      const char *value=strstr(line,keys[k]);assert(value && value[strlen(keys[k])]!=',');
    }
    now_ms+=10;zed_f9p_reset_stream(F9P_A);
    p=release(true,0,false);
    assert(p.heading_valid && p.speed_valid);
    if(!weak)assert(p.position_valid && !p.absolute_position_valid);
  }
}
int main(int argc, char **argv)
{
  assert(argc == 1 || (argc == 2 && strcmp(argv[1], "--fixtures") == 0));
  emit_fixtures = argc == 2;
  replay_stationary_initial_heading_and_weak_fix();
  replay_direction(0U, 0.0F, SPEED_MPS);
  replay_direction(1U, 90.0F, SPEED_MPS);
  replay_direction(2U, 180.0F, SPEED_MPS);
  replay_direction(3U, 270.0F, SPEED_MPS);
  replay_direction(4U, 90.0F, -SPEED_MPS);
  replay_cold_start_without_gnss();
  replay_gnss_velocity_without_wheels();
  fprintf(emit_fixtures ? stderr : stdout,
          "Navigation production replay: 4 compass directions + reverse, 5 s GNSS outages, recovery, stale inputs and cold start; %u poses / %u protocol lines checked\n",
          checked_poses, checked_lines);
  return 0;
}

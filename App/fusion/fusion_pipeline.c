#include "fusion_pipeline.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "chassis_can.h"
#include "fusion_output.h"
#include "fusion_dr.h"
#include "fusion_debug.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define PI_F 3.14159265358979323846F
#define RAD_TO_DEG (180.0F / PI_F)
#define DEG_TO_RAD (PI_F / 180.0F)
static fusion_frame_t out;
static FusionPose_t pose;
static WheelSpeedData wheel;
static fusion_nav_diag_t nav;
static uint32_t last_step_ms, last_aiding_ms;
static uint8_t have_step, previous_wheel_ok, previous_nav_ok;
static float previous_speed, previous_east_speed, previous_north_speed;
static uint8_t previous_imu_ok, aligned;
static float previous_imu_deg, compass_deg, heading_offset_deg;
static uint32_t last_dual_ms;
static uint8_t have_dual;
static uint8_t course_count, course_source;
static uint32_t course_ms;
static float course_compass_deg, course_imu_deg;
static gnss_sample_t anchor;
static float anchor_east, anchor_north;
static uint8_t have_anchor, accepted_id;
static uint32_t examined_ms[2];
static uint8_t have_examined[2], recovering;
static uint32_t recovery_last_ms;
static float recovery_east, recovery_north;
static uint8_t previous_gnss_ok, recovery_source, recovery_far;
static uint32_t static_candidate_ms, moving_candidate_ms, drift_last_ms;
static uint8_t static_candidate, moving_candidate, stationary, static_hold, static_degraded;
static uint8_t drift_reject_count, integrity_reference_valid;
static float static_ref_east, static_ref_north;
static float integrity_east, integrity_north, integrity_ref_east, integrity_ref_north;
static float integrity_ref_dr_east, integrity_ref_dr_north;
static float heading_imu_deg, heading_dual_deg, heading_error_deg;
static uint8_t heading_dual_valid, heading_dual_carr;
static uint32_t heading_dual_age_ms;
static const char *heading_source;
static uint8_t gnss_ok(const gnss_sample_t *g, uint32_t now);

static void update_motion_state(uint32_t now, uint8_t imu_ok, uint8_t wheel_nav_ok)
{
  const gnss_sample_t *g=gnss_ok(&out.gnss_a,now)?&out.gnss_a:&out.gnss_b;
  uint8_t gv=(uint8_t)(gnss_ok(g,now)&&g->velocity_vector_valid&&
      isfinite(g->velocity_east_mps)&&isfinite(g->velocity_north_mps));
  float gs=gv?hypotf(g->velocity_east_mps,g->velocity_north_mps):0.0F;
  nav.gnss_speed_observed=gv;
  nav.gnss_speed_consistent=(uint8_t)(gv&&fabsf(gs-fabsf(wheel.vehicle_speed_mps))<=fmaxf(0.5F,0.2F*gs));
  uint8_t sensors_ok = (uint8_t)(imu_ok && out.imu.raw_valid &&
      (uint32_t)(now-out.imu.raw_timestamp_ms)<=FUSION_IMU_MAX_AGE_MS &&
      isfinite(out.imu.gyro_rps[0]) && isfinite(out.imu.gyro_rps[1]) &&
      isfinite(out.imu.gyro_rps[2]) && wheel_nav_ok);
  float gyro = sensors_ok ? sqrtf(out.imu.gyro_rps[0]*out.imu.gyro_rps[0]+
      out.imu.gyro_rps[1]*out.imu.gyro_rps[1]+out.imu.gyro_rps[2]*out.imu.gyro_rps[2]) : INFINITY;
  uint8_t still = (uint8_t)(sensors_ok && fabsf(wheel.vehicle_speed_mps)<=FUSION_STATIC_ENTER_SPEED_MPS &&
      gyro<=FUSION_STATIC_ENTER_GYRO_RPS);
  uint8_t moving = (uint8_t)(sensors_ok && (fabsf(wheel.vehicle_speed_mps)>=FUSION_STATIC_EXIT_SPEED_MPS ||
      gyro>=FUSION_STATIC_EXIT_GYRO_RPS));
  if (!sensors_ok) {
    stationary=static_candidate=moving_candidate=static_hold=0U;
    static_candidate_ms=moving_candidate_ms=0U;
    nav.stationary=nav.static_hold=0U;
    return;
  }
  if (still) {
    moving_candidate=0U;
    if (!stationary) {
      if (!static_candidate) { static_candidate=1U; static_candidate_ms=now; }
      if ((uint32_t)(now-static_candidate_ms)>=FUSION_STATIC_ENTER_MS) {
        stationary=1U; static_candidate=0U;
        if (have_anchor && integrity_reference_valid) {
          static_ref_east=anchor_east; static_ref_north=anchor_north;
          static_hold=1U; static_degraded=0U; drift_reject_count=0U;
        }
      }
    }
  } else {
    static_candidate=0U;
    if (moving) {
      if (!moving_candidate) { moving_candidate=1U; moving_candidate_ms=now; }
      if ((uint32_t)(now-moving_candidate_ms)>=FUSION_STATIC_EXIT_MS) {
        stationary=static_hold=static_degraded=moving_candidate=0U;
        drift_reject_count=0U;
      }
    } else moving_candidate=0U;
  }
  nav.stationary=stationary; nav.static_hold=static_hold; nav.static_degraded=static_degraded;
  nav.drift_reject_count=drift_reject_count;
}

static float wrap_deg(float d)
{
  float wrapped = fmodf(d, 360.0F);
  return wrapped < 0.0F ? wrapped + 360.0F : wrapped;
}

static float shortest_deg(float d)
{
  return remainderf(d, 360.0F);
}

static uint8_t euler_ok(const imu_sample_t *imu, uint32_t now)
{
  return (uint8_t)(imu->state == SENSOR_ONLINE && imu->euler_valid &&
      (now - imu->euler_timestamp_ms) <= FUSION_IMU_MAX_AGE_MS &&
      isfinite(imu->euler_rad[0]) && isfinite(imu->euler_rad[1]) &&
      isfinite(imu->euler_rad[2]) &&
      fabsf(imu->euler_rad[0]) <= 4.0F * PI_F &&
      fabsf(imu->euler_rad[1]) <= 4.0F * PI_F &&
      fabsf(imu->euler_rad[2]) <= 4.0F * PI_F);
}

static uint8_t gnss_ok(const gnss_sample_t *g, uint32_t now)
{
  return (uint8_t)(g->state == SENSOR_ONLINE &&
      (now - g->timestamp_ms) <= FUSION_GNSS_MAX_AGE_MS && g->rtk_status != 0U &&
      isfinite(g->latitude_deg) && fabs(g->latitude_deg) < 89.9 &&
      isfinite(g->longitude_deg) && fabs(g->longitude_deg) <= 180.0 &&
      isfinite(g->height_m) && isfinite(g->horizontal_accuracy_m) &&
      g->horizontal_accuracy_m >= 0.0F &&
      g->horizontal_accuracy_m <= FUSION_GNSS_MAX_HACC_M);
}

static uint8_t bootstrap_course(uint32_t now, uint8_t imu_continuous, float imu_deg)
{
  if (!imu_continuous) course_count=0U;
  if (!imu_continuous || !wheel.valid || wheel.timeout || wheel.direction_mismatch ||
      wheel.slip_suspected || (now-wheel.timestamp_ms)>FUSION_WHEEL_MAX_AGE_MS ||
      !isfinite(wheel.vehicle_speed_mps) || fabsf(wheel.vehicle_speed_mps)<FUSION_COURSE_MIN_SPEED_MPS ||
      fabsf(wheel.vehicle_speed_mps)>FUSION_MAX_WHEEL_SPEED_MPS ||
      !out.imu.raw_valid || (now-out.imu.raw_timestamp_ms)>FUSION_IMU_MAX_AGE_MS ||
      !isfinite(out.imu.gyro_rps[2]) || fabsf(out.imu.gyro_rps[2])>FUSION_COURSE_MAX_GYRO_RPS) {
    course_count=0U; return 0U;
  }
  uint8_t source=gnss_ok(&out.gnss_a,now)?0U:1U;
  const gnss_sample_t *g=source?&out.gnss_b:&out.gnss_a;
  if (!gnss_ok(g,now)) return 0U;
  float speed=hypotf(g->velocity_east_mps,g->velocity_north_mps);
  if (!g->velocity_vector_valid || !isfinite(speed) || speed<FUSION_COURSE_MIN_SPEED_MPS ||
      speed>FUSION_MAX_WHEEL_SPEED_MPS || !isfinite(g->velocity_accuracy_mps) ||
      g->velocity_accuracy_mps<0.0F || g->velocity_accuracy_mps>FUSION_COURSE_MAX_SACC_MPS ||
      fabsf(speed-fabsf(wheel.vehicle_speed_mps))>fmaxf(0.5F,0.2F*speed)) {
    course_count=0U; return 0U;
  }
  if (course_count && source==course_source && g->timestamp_ms==course_ms) return 0U;
  float candidate=wrap_deg(atan2f(g->velocity_east_mps,g->velocity_north_mps)*RAD_TO_DEG +
      (wheel.vehicle_speed_mps<0.0F?180.0F:0.0F));
  if (course_count && (source!=course_source ||
      (g->timestamp_ms-course_ms)>FUSION_GNSS_RECOVERY_MAX_GAP_MS ||
      fabsf(shortest_deg(candidate-course_compass_deg-FUSION_IMU_YAW_TO_COMPASS_SIGN*
          shortest_deg(imu_deg-course_imu_deg)))>FUSION_COURSE_MAX_ERROR_DEG)) course_count=0U;
  course_source=source;course_ms=g->timestamp_ms;
  course_compass_deg=candidate;course_imu_deg=imu_deg;
  if (course_count<FUSION_COURSE_ALIGN_FIXES)course_count++;
  if (course_count<FUSION_COURSE_ALIGN_FIXES)return 0U;
  compass_deg=candidate;aligned=1U;nav.heading_alignment_source=2U;
  return 1U;
}

static void update_heading(uint32_t now, uint8_t imu_ok, uint8_t time_ok, uint32_t debug_mask)
{
  const zed_f9p_stats_t *dual = zed_f9p_stats(F9P_B);
  uint8_t dual_ok = (uint8_t)(zed_f9p_heading_is_fresh(F9P_B, now) &&
      !(debug_mask & FUSION_DEBUG_MASK_HEADING));
  uint8_t new_dual = (uint8_t)(dual_ok &&
      (!have_dual || last_dual_ms != dual->last_valid_tick_ms));
  uint8_t imu_continuous = (uint8_t)(imu_ok && previous_imu_ok && time_ok);
  float imu_deg = imu_ok ? wrap_deg(out.imu.euler_rad[2] * RAD_TO_DEG) : 0.0F;
  float target = wrap_deg((float)dual->last_valid_vehicle_heading_1e5deg * 1.0e-5F);

  heading_imu_deg = imu_deg;
  heading_dual_deg = target;
  heading_dual_valid = dual_ok;
  heading_dual_carr = dual->last_valid_carr;
  heading_dual_age_ms = dual->relpos_last_valid_count == 0U ? UINT32_MAX :
      now - dual->last_valid_tick_ms;
  heading_error_deg = 0.0F;
  pose.heading_valid = 0U;
  pose.fused_heading_valid = 0U;
  heading_source = "UNALIGNED";

  /* An unobserved IMU interval cannot be reconstructed from held yaw. */
  if (!imu_continuous) { aligned = 0U; nav.heading_alignment_source=0U; }
  if (aligned && imu_continuous) {
    compass_deg = wrap_deg(compass_deg + FUSION_IMU_YAW_TO_COMPASS_SIGN *
        shortest_deg(imu_deg - previous_imu_deg));
    pose.heading_valid = 1U;
    heading_source = "IMU_ALIGNED";
  }
  if (dual_ok) {
    if (!aligned || nav.heading_alignment_source==3U) {
      compass_deg = target;
      /* After an IMU gap, a cached pre-gap dual sample cannot realign DR. */
      aligned = (uint8_t)(imu_ok && new_dual);
      if(aligned)nav.heading_alignment_source=1U;
      pose.heading_valid = 1U;
      heading_source = "DUAL_GNSS";
    } else if (new_dual) {
      float correction;
      heading_error_deg = shortest_deg(target - compass_deg);
      if (fabsf(heading_error_deg) <= FUSION_HEADING_INNOVATION_MAX_DEG) {
        correction = heading_error_deg * (dual->last_valid_carr == 2U ? 0.35F : 0.12F);
        /* Bound a measurement correction independently of loop frequency. */
        if (correction > FUSION_HEADING_CORRECTION_MAX_DEG) correction = FUSION_HEADING_CORRECTION_MAX_DEG;
        if (correction < -FUSION_HEADING_CORRECTION_MAX_DEG) correction = -FUSION_HEADING_CORRECTION_MAX_DEG;
        compass_deg = wrap_deg(compass_deg + correction);
        heading_source = "DUAL_GNSS";
      } else {
        nav.rejected_heading++;
      }
    }
    last_dual_ms = dual->last_valid_tick_ms;
    have_dual = 1U;
  }
  if ((!aligned || nav.heading_alignment_source==3U) && !dual_ok && bootstrap_course(now,imu_continuous,imu_deg)) {
    pose.heading_valid=1U;heading_source="COURSE_INIT";
  }
  /* Stationary initialization must provide a best-effort heading even before
   * absolute alignment. Raw IMU yaw establishes a provisional compass reference. */
  if (!aligned && imu_ok && !dual_ok) {
    compass_deg=wrap_deg(FUSION_IMU_YAW_TO_COMPASS_SIGN*imu_deg+heading_offset_deg);
    aligned=1U;nav.heading_alignment_source=3U;
    pose.heading_valid=1U;heading_source="IMU_INITIAL";
  }
  if (aligned && nav.heading_alignment_source==3U && pose.heading_valid)
    heading_source="IMU_PROVISIONAL";
  if (pose.heading_valid) {
    pose.yaw = compass_deg * DEG_TO_RAD;
    pose.estimate_flags |= FUSION_ESTIMATE_HEADING;
    if(imu_ok)heading_offset_deg=shortest_deg(compass_deg-FUSION_IMU_YAW_TO_COMPASS_SIGN*imu_deg);
  }
  pose.fused_heading_valid = pose.heading_valid;
  previous_imu_deg = imu_deg;
  previous_imu_ok = imu_ok;
  nav.heading_aligned = aligned;
}

static void start_recovery(void)
{
  if (!recovering) {
    recovering = 1U;
    nav.recovery_count = 0U;
  }
}

enum { CANDIDATE_REJECT = 0, CANDIDATE_WAIT = 1, CANDIDATE_ACCEPT = 2 };

static uint8_t candidate_acceptable(const gnss_sample_t *g, uint8_t source,
                                     uint32_t now, float east, float north)
{
  float age_s, limit, innovation;
  uint8_t far;
  if (!have_anchor) return CANDIDATE_ACCEPT;
  age_s = (float)(now - last_aiding_ms) * 0.001F;
  /* This is an outlier gate, NOT an accuracy/covariance estimate. */
  limit = 3.0F * (anchor.horizontal_accuracy_m + g->horizontal_accuracy_m) +
      0.25F * nav.dr_distance_m + 0.5F * age_s;
  if (!nav.continuous) limit += FUSION_MAX_WHEEL_SPEED_MPS * age_s;
  if (limit < FUSION_GNSS_INNOVATION_MIN_M) limit = FUSION_GNSS_INNOVATION_MIN_M;
  if (limit > FUSION_GNSS_INNOVATION_MAX_M) limit = FUSION_GNSS_INNOVATION_MAX_M;
  innovation = hypotf(east - pose.local_east_m, north - pose.local_north_m);
  far = (uint8_t)(innovation > limit);
  /* Static recovery has already passed its own held-reference gate. Reusing
   * the earlier moving integrity reference here can permanently reject a fix
   * near the CURRENT static anchor after a legitimate GNSS correction. */
  if (!static_hold && (!far || nav.limit_exceeded) && integrity_reference_valid && nav.continuous) {
    float expected_east=integrity_ref_east+integrity_east-integrity_ref_dr_east;
    float expected_north=integrity_ref_north+integrity_north-integrity_ref_dr_north;
    float err=hypotf(east-expected_east,north-expected_north);
    float gate=fmaxf(FUSION_DRIFT_MIN_GATE_M,
        FUSION_DRIFT_HACC_SCALE*(anchor.horizontal_accuracy_m+g->horizontal_accuracy_m))+
        FUSION_DRIFT_DISTANCE_SCALE*hypotf(integrity_east-integrity_ref_dr_east,
                                           integrity_north-integrity_ref_dr_north);
    if (err>gate) {
      if (!drift_last_ms || (uint32_t)(g->timestamp_ms-drift_last_ms)>=FUSION_DRIFT_WINDOW_MS) {
        if (drift_reject_count<255U) drift_reject_count++;
        drift_last_ms=g->timestamp_ms;
      }
      nav.drift_reject_count=drift_reject_count;
      if (drift_reject_count>=FUSION_DRIFT_REJECT_COUNT) {
        nav.rejected_gnss++; start_recovery(); return CANDIDATE_REJECT;
      }
      return CANDIDATE_WAIT;
    }
    drift_reject_count=0U; drift_last_ms=g->timestamp_ms; nav.drift_reject_count=0U;
  }
  if (far && nav.continuous) {
    nav.rejected_gnss++;
    start_recovery();
    nav.recovery_count = 0U;
    return CANDIDATE_REJECT;
  }
  /* Once the motion path is broken, the old prediction cannot permanently
   * reject a real relocation. Five coherent fixes can establish a new anchor. */
  if (far) start_recovery();
  if (recovering) {
    uint8_t required = far ? FUSION_GNSS_REANCHOR_FIXES : FUSION_GNSS_RECOVERY_FIXES;
    if (nav.recovery_count && (source != recovery_source || far != recovery_far))
      nav.recovery_count = 0U;
    if (nav.recovery_count != 0U) {
      uint32_t elapsed = g->timestamp_ms - recovery_last_ms;
      float consistency = FUSION_GNSS_RECOVERY_MARGIN_M +
          FUSION_MAX_WHEEL_SPEED_MPS * (float)elapsed * 0.001F;
      if (elapsed == 0U) return CANDIDATE_WAIT;
      if (elapsed > FUSION_GNSS_RECOVERY_MAX_GAP_MS ||
          hypotf(east - recovery_east, north - recovery_north) > consistency)
        nav.recovery_count = 0U;
    }
    recovery_source = source;
    recovery_far = far;
    recovery_last_ms = g->timestamp_ms;
    recovery_east = east;
    recovery_north = north;
    nav.recovery_count++;
    if (nav.recovery_count < required) return CANDIDATE_WAIT;
  }
  return CANDIDATE_ACCEPT;
}

static uint8_t update_gnss(uint32_t now, uint8_t raw_a_ok, uint8_t raw_b_ok)
{
  const gnss_sample_t *samples[2] = {&out.gnss_a, &out.gnss_b};
  uint8_t raw_ok[2] = {raw_a_ok, raw_b_ok};
  uint8_t selected = (uint8_t)(recovering && nav.recovery_count && raw_ok[recovery_source] ?
      recovery_source : have_anchor && raw_ok[accepted_id] ? accepted_id : raw_a_ok ? 0U : 1U);
  uint8_t current_ok;
  pose.gnss_a_valid = 0U;
  pose.gnss_b_valid = 0U;
  if (!raw_a_ok && !raw_b_ok) {
    if (have_anchor) start_recovery();
    return 0U;
  }
  current_ok = (uint8_t)(have_anchor && raw_ok[accepted_id] &&
      samples[accepted_id]->timestamp_ms == anchor.timestamp_ms);
  if (have_anchor && !current_ok && !previous_gnss_ok) start_recovery();

  if (static_hold && have_anchor) {
    const gnss_sample_t *g=samples[accepted_id];
    if (!raw_ok[accepted_id]) { start_recovery();current_ok=0U; }
    if (raw_ok[accepted_id] && (!have_examined[accepted_id] || examined_ms[accepted_id]!=g->timestamp_ms)) {
      double e=0.0,n=0.0;
      if (nav.origin_valid) Fusion_Dr_Wgs84ToEnu(nav.origin_latitude_deg,nav.origin_longitude_deg,
          g->latitude_deg,g->longitude_deg,&e,&n);
      float drift=hypotf((float)e-static_ref_east,(float)n-static_ref_north);
      /* Receiver hAcc is a quality hint, not a proven covariance. A fixed
       * sub-metre threshold must not reject every ordinary indoor GNSS fix. */
      float noise_gate=FUSION_DRIFT_HACC_SCALE*
          hypotf(anchor.horizontal_accuracy_m,g->horizontal_accuracy_m);
      float static_gate=fmaxf(FUSION_STATIC_GNSS_DRIFT_M,noise_gate);
      float hard_gate=fmaxf(FUSION_STATIC_HARD_JUMP_M,2.0F*noise_gate);
      examined_ms[accepted_id]=g->timestamp_ms;have_examined[accepted_id]=1U;
      if (drift>static_gate) {
        if (drift_reject_count<255U) drift_reject_count++;
        nav.drift_reject_count=drift_reject_count;
        if (drift>hard_gate || drift_reject_count>=FUSION_DRIFT_REJECT_COUNT) {
          static_degraded=1U;nav.static_degraded=1U;nav.rejected_gnss++;start_recovery();current_ok=0U;
        }
      } else {
        drift_reject_count=0U;nav.drift_reject_count=0U;
        if (recovering && (!nav.recovery_count || recovery_source==accepted_id) &&
            candidate_acceptable(g,accepted_id,now,(float)e,(float)n)==CANDIDATE_ACCEPT) {
          recovering=static_degraded=0U;nav.static_degraded=0U;
          nav.recovery_count=0U;nav.continuous=1U;nav.dr_distance_m=0.0F;
        }
      }
    }
    /* A valid fix can still fail integrity. Do not let the preferred receiver
     * monopolize static recovery while the other has coherent fresh fixes.
     * The held spatial reference stays unchanged; inspect at most one extra
     * receiver and require the ordinary distinct-epoch confirmation. */
    if (static_degraded || recovering) {
      uint8_t other=(uint8_t)(accepted_id^1U);
      const gnss_sample_t *fallback=samples[other];
      if (raw_ok[other] && (!have_examined[other] || examined_ms[other]!=fallback->timestamp_ms)) {
        double e=0.0,n=0.0;
        if (nav.origin_valid) Fusion_Dr_Wgs84ToEnu(nav.origin_latitude_deg,nav.origin_longitude_deg,
            fallback->latitude_deg,fallback->longitude_deg,&e,&n);
        float gate=fmaxf(FUSION_STATIC_GNSS_DRIFT_M,FUSION_DRIFT_HACC_SCALE*
            hypotf(anchor.horizontal_accuracy_m,fallback->horizontal_accuracy_m));
        examined_ms[other]=fallback->timestamp_ms;have_examined[other]=1U;
        if (hypotf((float)e-static_ref_east,(float)n-static_ref_north)<=gate) {
          if (candidate_acceptable(fallback,other,now,(float)e,(float)n)==CANDIDATE_ACCEPT) {
            accepted_id=other;g=fallback;
            recovering=static_degraded=0U;nav.static_degraded=0U;
            drift_reject_count=nav.drift_reject_count=0U;
            nav.recovery_count=0U;nav.continuous=1U;nav.dr_distance_m=0.0F;
          }
        } else {
          nav.rejected_gnss++;
        }
      }
    }
    if (raw_ok[accepted_id] && !static_degraded && !recovering) {
      pose.local_east_m=static_ref_east;pose.local_north_m=static_ref_north;
      pose.latitude=anchor.latitude_deg;pose.longitude=anchor.longitude_deg;pose.altitude=anchor.height_m;
      /* Refresh observation age without feeding static position noise back
       * into the held spatial reference. */
      last_aiding_ms=g->timestamp_ms;
      anchor.horizontal_accuracy_m=g->horizontal_accuracy_m;
      anchor.rtk_status=g->rtk_status;
      current_ok=1U;
    }
    nav.stationary=stationary;nav.static_hold=static_hold;nav.static_degraded=static_degraded;
    if (current_ok) { pose.gnss_a_valid=(uint8_t)(accepted_id==0U);pose.gnss_b_valid=(uint8_t)(accepted_id==1U);pose.fix_type=anchor.rtk_status; }
    return current_ok;
  }

  /* At most two candidate inspections per release; a waiting recovery source
   * owns its sequence, so two receivers cannot accelerate confirmation. */
  for (uint8_t attempt = 0U; attempt < 2U; ++attempt, selected ^= 1U) {
    const gnss_sample_t *g = samples[selected];
    double east = 0.0, north = 0.0;
    uint8_t decision;
    if (!raw_ok[selected]) continue;
    if (have_examined[selected] && examined_ms[selected] == g->timestamp_ms) {
      if (recovering && nav.recovery_count && recovery_source == selected) break;
      if (current_ok && !recovering) break;
      continue;
    }
    examined_ms[selected] = g->timestamp_ms;
    have_examined[selected] = 1U;
    if (nav.origin_valid) {
      Fusion_Dr_Wgs84ToEnu(nav.origin_latitude_deg, nav.origin_longitude_deg,
                           g->latitude_deg, g->longitude_deg, &east, &north);
    }
    decision = candidate_acceptable(g, selected, now, (float)east, (float)north);
    if (decision == CANDIDATE_REJECT) {
      current_ok = 0U;
      continue;
    }
    if (decision == CANDIDATE_WAIT) {
      current_ok = 0U;
      break;
    }
    if (!nav.origin_valid) {
      nav.origin_latitude_deg = g->latitude_deg;
      nav.origin_longitude_deg = g->longitude_deg;
      nav.origin_valid = 1U;
    }
    /* A confirmed correction after an input gap establishes the new integrity
     * reference even when it was INSIDE the expanded recovery innovation gate.
     * Otherwise the next outage compares against a stale pre-gap reference. */
    if (!integrity_reference_valid || !nav.continuous || (recovering && recovery_far)) {
      integrity_ref_east=(float)east;integrity_ref_north=(float)north;
      integrity_ref_dr_east=integrity_east;integrity_ref_dr_north=integrity_north;
      integrity_reference_valid=1U;drift_reject_count=0U;
    }
    if (recovering && recovery_far) nav.reanchors++;
    anchor = *g;
    last_aiding_ms=g->timestamp_ms;
    anchor_east = (float)east;
    anchor_north = (float)north;
    pose.local_east_m = anchor_east;
    pose.local_north_m = anchor_north;
    pose.estimate_flags |= FUSION_ESTIMATE_GEODETIC|FUSION_ESTIMATE_LOCAL|FUSION_ESTIMATE_GNSS_ACCURACY;
    pose.latitude = g->latitude_deg;
    pose.longitude = g->longitude_deg;
    pose.altitude = g->height_m;
    accepted_id = selected;
    have_anchor = 1U;
    if (stationary) { static_ref_east=(float)east;static_ref_north=(float)north;static_hold=1U;static_degraded=0U;nav.static_hold=1U; }
    recovering = recovery_far = 0U;
    nav.recovery_count = 0U;
    nav.dr_distance_m = 0.0F;
    nav.continuous = 1U;
    current_ok = 1U;
    break;
  }
  if (recovering) current_ok = 0U;
  if (current_ok) {
    pose.gnss_a_valid = (uint8_t)(accepted_id == 0U);
    pose.gnss_b_valid = (uint8_t)(accepted_id == 1U);
    pose.fix_type = anchor.rtk_status;
  }
  return current_ok;
}

void fusion_pipeline_init(void)
{
  memset(&out, 0, sizeof(out));
  memset(&pose, 0, sizeof(pose));
  memset(&wheel, 0, sizeof(wheel));
  memset(&nav, 0, sizeof(nav));
  memset(&anchor, 0, sizeof(anchor));
  memset(examined_ms, 0, sizeof(examined_ms));
  memset(have_examined, 0, sizeof(have_examined));
  last_step_ms = last_dual_ms = recovery_last_ms = last_aiding_ms = 0U;
  course_count=course_source=0U;course_ms=0U;course_compass_deg=course_imu_deg=0.0F;
  have_step = previous_wheel_ok = previous_nav_ok = previous_imu_ok = 0U;
  aligned = have_dual = have_anchor = accepted_id = recovering = previous_gnss_ok = 0U;
  recovery_source = recovery_far = 0U;
  previous_speed = previous_east_speed = previous_north_speed = 0.0F;
  previous_imu_deg = compass_deg = heading_offset_deg = anchor_east = anchor_north = 0.0F;
  recovery_east = recovery_north = 0.0F;
  static_candidate_ms=moving_candidate_ms=drift_last_ms=0U;
  static_candidate=moving_candidate=stationary=static_hold=static_degraded=0U;
  drift_reject_count=integrity_reference_valid=0U;
  static_ref_east=static_ref_north=0.0F;
  integrity_east=integrity_north=integrity_ref_east=integrity_ref_north=0.0F;
  integrity_ref_dr_east=integrity_ref_dr_north=0.0F;
  heading_imu_deg = heading_dual_deg = heading_error_deg = 0.0F;
  heading_dual_valid = heading_dual_carr = 0U;
  heading_dual_age_ms = UINT32_MAX;
  heading_source = "UNALIGNED";
  /* Reset the published pose as well as private state. */
  Fusion_Output_Update(&pose);
}

void fusion_pipeline_step_100hz(uint32_t now)
{
  uint32_t elapsed_ms = now - last_step_ms;
  uint32_t debug_mask;
  uint8_t time_ok = (uint8_t)(have_step && elapsed_ms <= FUSION_INTEGRATION_MAX_GAP_MS);
  uint8_t imu_ok, wheel_ok, wheel_nav_ok, motion_ok, good_gnss;
  float dt = time_ok ? (float)elapsed_ms * 0.001F : 0.0F;
  float ve = 0.0F, vn = 0.0F;
  out.timestamp_ms = now;
  out.imu = *yb_mra02_latest();
  out.gnss_a = *zed_f9p_latest(F9P_A);
  out.gnss_b = *zed_f9p_latest(F9P_B);
  out.wheels = *chassis_can_latest();
  debug_mask = fusion_debug_mask();
  /* Only the fusion snapshots are masked. The production build's debug
   * accessor is immutable zero; receiver parsing and monitoring continue. */
  if (debug_mask & FUSION_DEBUG_MASK_A) {
    out.gnss_a.state = SENSOR_OFFLINE;out.gnss_a.position_observed=0U;
    out.gnss_a.ground_speed_valid = out.gnss_a.velocity_vector_valid = 0U;
  }
  if (debug_mask & FUSION_DEBUG_MASK_B) {
    out.gnss_b.state = SENSOR_OFFLINE;out.gnss_b.position_observed=0U;
    out.gnss_b.ground_speed_valid = out.gnss_b.velocity_vector_valid = 0U;
  }
  imu_ok = euler_ok(&out.imu, now);
  wheel_ok = (uint8_t)(wheel.valid && !wheel.timeout &&
      (now - wheel.timestamp_ms) <= FUSION_WHEEL_MAX_AGE_MS &&
      isfinite(wheel.vehicle_speed_mps) && fabsf(wheel.vehicle_speed_mps) <= FUSION_MAX_WHEEL_SPEED_MPS);
  wheel_nav_ok = (uint8_t)(wheel_ok && !wheel.direction_mismatch && !wheel.slip_suspected);
  if (have_step && !time_ok) {
    nav.time_gaps++;
    nav.continuous = 0U;
  }
  pose.timestamp_ms = now;
  pose.position_valid = pose.absolute_position_valid = 0U;
  pose.velocity_valid = pose.velocity_vector_valid = pose.speed_valid = 0U;
  /* Keep last numerical estimates when evidence expires; flags still revoke freshness. */
  pose.fix_type = 0U;
  pose.imu_valid = imu_ok;
  pose.attitude_valid = imu_ok;
  pose.wheel_valid = wheel_ok;
  pose.wheel_source = wheel_ok ? (uint8_t)wheel.source : WHEEL_SOURCE_NONE;
  if (imu_ok) {
    pose.roll = out.imu.euler_rad[0];
    pose.pitch = out.imu.euler_rad[1];
  }
  update_heading(now, imu_ok, time_ok, debug_mask);
  update_motion_state(now, imu_ok, wheel_nav_ok);
  motion_ok = (uint8_t)(wheel_nav_ok && imu_ok && aligned && pose.heading_valid);
  if (motion_ok) Fusion_Dr_Project(wheel.vehicle_speed_mps, pose.yaw, &ve, &vn);
  if (have_step) {
    if (time_ok && previous_nav_ok && motion_ok) {
      Fusion_Dr_Integrate(&pose.local_east_m, &pose.local_north_m,
          0.5F * (previous_east_speed + ve), 0.5F * (previous_north_speed + vn), dt);
      pose.estimate_flags |= FUSION_ESTIMATE_LOCAL;
      nav.dr_distance_m += 0.5F * (fabsf(previous_speed) + fabsf(wheel.vehicle_speed_mps)) * dt;
      if (integrity_reference_valid)
        Fusion_Dr_Integrate(&integrity_east,&integrity_north,
            0.5F*(previous_east_speed+ve),0.5F*(previous_north_speed+vn),dt);
    } else {
      /* Never resume after unobserved motion using the old anchor. */
      nav.continuous = 0U;
    }
  }
  if (wheel_ok && previous_wheel_ok && time_ok) {
    pose.wheel_distance_m = Fusion_WheelDistance_Step(pose.wheel_distance_m,
        0.5F * (fabsf(previous_speed) + fabsf(wheel.vehicle_speed_mps)), dt);
  }
  good_gnss = update_gnss(now, gnss_ok(&out.gnss_a, now), gnss_ok(&out.gnss_b, now));
  nav.dr_age_ms = have_anchor ? now - anchor.timestamp_ms : 0U;
  nav.aiding_age_ms = have_anchor ? now-last_aiding_ms : 0U;
  nav.limit_exceeded = (uint8_t)(have_anchor && (nav.aiding_age_ms > FUSION_DR_MAX_AGE_MS ||
      nav.dr_distance_m > FUSION_DR_MAX_DISTANCE_M));
  /* Continue best-effort prediction after a quality budget is exceeded. Missing
   * time is skipped; continuous remains false until a fresh GNSS anchor. */
  nav.dr_active = (uint8_t)(!good_gnss && motion_ok && have_anchor);
  nav.position_source = good_gnss ? FUSION_POSITION_GNSS :
      nav.dr_active ? FUSION_POSITION_DR : FUSION_POSITION_NONE;
  pose.position_valid = (uint8_t)(good_gnss || (nav.dr_active && nav.continuous && !nav.limit_exceeded));
  pose.absolute_position_valid = good_gnss;
  if (have_anchor) pose.position_accuracy = anchor.horizontal_accuracy_m;
  if (have_anchor && (nav.continuous || nav.dr_active)) {
    Fusion_Dr_EnuToWgs84(anchor.latitude_deg, anchor.longitude_deg,
        (double)pose.local_east_m - anchor_east,
        (double)pose.local_north_m - anchor_north, &pose.latitude, &pose.longitude);
  }
  if (wheel_ok) {
    pose.estimate_flags |= FUSION_ESTIMATE_SPEED;
    pose.vehicle_speed_mps = wheel.vehicle_speed_mps;
    pose.speed_valid = 1U;
    if (wheel_nav_ok && pose.heading_valid) {
      Fusion_Dr_Project(wheel.vehicle_speed_mps, pose.yaw, &pose.velocity_x, &pose.velocity_y);
      pose.velocity_vector_valid = 1U;
    }
  }
  if (!pose.velocity_vector_valid && good_gnss && anchor.velocity_vector_valid &&
      isfinite(anchor.velocity_east_mps) && isfinite(anchor.velocity_north_mps) &&
      hypotf(anchor.velocity_east_mps, anchor.velocity_north_mps) <= FUSION_MAX_WHEEL_SPEED_MPS) {
    pose.velocity_x = anchor.velocity_east_mps;
    pose.velocity_y = anchor.velocity_north_mps;
    pose.velocity_vector_valid = 1U;
    if (!wheel_ok && pose.heading_valid) {
      /* Longitudinal signed speed, not unsigned GNSS ground-speed magnitude. */
      pose.vehicle_speed_mps = pose.velocity_x * sinf(pose.yaw) + pose.velocity_y * cosf(pose.yaw);
      pose.speed_valid = 1U;
      pose.estimate_flags |= FUSION_ESTIMATE_SPEED;
    }
  }
  if (!have_anchor) {
    const gnss_sample_t *candidate=out.gnss_a.position_observed?&out.gnss_a:&out.gnss_b;
    if(candidate->position_observed && (now-candidate->timestamp_ms)<=FUSION_GNSS_MAX_AGE_MS &&
       isfinite(candidate->latitude_deg) && isfinite(candidate->longitude_deg) &&
       fabs(candidate->latitude_deg)<=90.0 && fabs(candidate->longitude_deg)<=180.0) {
      pose.latitude=candidate->latitude_deg;pose.longitude=candidate->longitude_deg;
      pose.altitude=candidate->height_m;pose.position_accuracy=candidate->horizontal_accuracy_m;
      pose.estimate_flags |= FUSION_ESTIMATE_GEODETIC|FUSION_ESTIMATE_LOCAL|FUSION_ESTIMATE_GNSS_ACCURACY;
    }
  }
  pose.velocity_valid = pose.velocity_vector_valid;
  pose.local_x_m = pose.local_east_m;
  pose.local_y_m = pose.local_north_m;
  pose.mode = Fusion_SelectMode(good_gnss, imu_ok, wheel_ok);
  previous_speed = wheel_ok ? wheel.vehicle_speed_mps : 0.0F;
  previous_east_speed = ve;
  previous_north_speed = vn;
  previous_wheel_ok = wheel_ok;
  previous_nav_ok = motion_ok;
  previous_gnss_ok = good_gnss;
  last_step_ms = now;
  have_step = 1U;
  Fusion_Output_Update(&pose);
}

void fusion_pipeline_set_wheel_speed(const WheelSpeedData *wheel_speed)
{
  wheel = wheel_speed != NULL ? *wheel_speed : (WheelSpeedData){0};
}

void fusion_pipeline_set_faults(uint32_t faults) { out.fault_bits = faults; }
const fusion_frame_t *fusion_pipeline_output(void) { return &out; }
const fusion_nav_diag_t *fusion_navigation_diag(void) { return &nav; }

void fusion_heading_diag(float *imu_deg, float *dual_deg, uint8_t *valid,
                         uint8_t *carr, uint32_t *age_ms, float *error_deg,
                         float *fused_deg, const char **source)
{
  if (imu_deg) *imu_deg = heading_imu_deg;
  if (dual_deg) *dual_deg = heading_dual_deg;
  if (valid) *valid = heading_dual_valid;
  if (carr) *carr = heading_dual_carr;
  if (age_ms) *age_ms = heading_dual_age_ms;
  if (error_deg) *error_deg = heading_error_deg;
  if (fused_deg) *fused_deg = compass_deg;
  if (source) *source = heading_source;
}

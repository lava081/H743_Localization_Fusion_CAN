#include "fusion_pipeline.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "chassis_can.h"
#include "fusion_output.h"
#include "fusion_dr.h"
#include "fusion_aiding.h"
#include "fusion_debug.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define PI_F 3.14159265358979323846F
#define RAD_TO_DEG (180.0F / PI_F)
#define DEG_TO_RAD (PI_F / 180.0F)
static fusion_frame_t out;
static FusionPose_t pose;
static fusion_history_t timing_history;
static fusion_evaluation_clock_fn_t evaluation_clock;
static fusion_gnss_measurement_fn_t gnss_measurement_clock;
static double timing_motion_east,timing_motion_north,timing_gyro_deg;
static double corrected_turn_total_deg;
static float observed_raw_compass_rate_dps, observed_corrected_rate_dps, heading_propagation_step_deg;
static uint64_t pose_sequence;
static uint32_t origin_epoch;
static fusion_input_time_t last_gnss_input;
static void invalidate_gnss_observations(void);
void fusion_pipeline_set_time_interfaces(fusion_evaluation_clock_fn_t eval,fusion_gnss_measurement_fn_t gnss)
{evaluation_clock=eval;gnss_measurement_clock=gnss;}
void fusion_pipeline_invalidate_timing(void)
{
  fusion_history_init(&timing_history);
  invalidate_gnss_observations();
  memset(&last_gnss_input,0,sizeof(last_gnss_input));
  memset(&pose.timing,0,sizeof(pose.timing));
}
static fusion_input_time_t receive_input(uint16_t source,uint32_t epoch,uint64_t sequence,uint64_t tick,uint8_t valid)
{return (fusion_input_time_t){.source_id=source,.source_epoch=epoch,.source_sequence=sequence,
  .event_tick_us=tick,.receive_tick_us=tick,.event=10,.event_time_valid=valid};}
static int delayed_delta(unsigned source,uint32_t tow,uint64_t *tick,double *east,double *north,double *gyro)
{
  if(!gnss_measurement_clock || !pose.timing.evaluation_time_valid)return 0;
  int known=gnss_measurement_clock(source,tow,pose.timing.evaluation_tick_us,tick);
  if(!known)return 0;
  if(known<0)return -1;
  if(*tick>pose.timing.evaluation_tick_us)return -1;
  if(*tick==pose.timing.evaluation_tick_us){*east=*north=*gyro=0;return 1;}
  if(!fusion_history_delta(&timing_history,*tick,east,north,gyro))return -1;
  return 1;
}

static WheelSpeedData wheel;
static fusion_nav_diag_t nav;
static uint32_t last_step_ms, last_aiding_ms, last_correction_ms, previous_imu_ms;
static fusion_aiding_t aiding[2];
static uint8_t correction_level;
static uint8_t have_step, previous_wheel_ok, previous_nav_ok;
static float previous_speed, previous_east_speed, previous_north_speed;
static uint8_t previous_imu_ok, aligned;
static uint32_t imu_source_epoch;
static uint8_t imu_domain_seen, imu_epoch_recovery_pending, manual_initial_reference_pending;
static float previous_imu_deg, compass_deg, heading_offset_deg;
static float gyro_motion_deg, gyro_step_deg, raw_gyro_motion_deg;
static fusion_gyro_calibration_t gyro_calibration;
static uint32_t last_dual_ms;
static uint8_t have_dual, have_heading_aid, heading_aid_good;
static uint32_t heading_aid_ms, heading_recovery_started_ms;
static float heading_recovery_target;
static uint8_t course_count, course_source;
static uint32_t course_ms;
static float course_compass_deg, course_imu_deg;
static gnss_sample_t anchor;
static float anchor_east, anchor_north;
static uint8_t have_anchor, accepted_id;
static uint32_t examined_ms[2];
static uint8_t have_examined[2], aid_pending[2], preserved_reject[2], recovering;
static uint32_t recovery_last_ms;
static float recovery_east, recovery_north;
static uint8_t recovery_source, recovery_far;
typedef struct {
  uint8_t count;
  uint32_t started_ms, last_ms;
  float east, north;
} reference_upgrade_t;
static reference_upgrade_t upgrades[2];
/* Receiver health is distinct from whether an already inspected epoch can
 * still be transported through the bounded motion history at this instant. */
typedef struct {
  uint32_t source_epoch,timestamp_ms,itow_ms;
  uint64_t sequence,order_sequence;
  uint32_t order_timestamp_ms,order_itow_ms;
  uint8_t seen,healthy;
} gnss_observation_t;
static gnss_observation_t observations[2];
static uint32_t timing_counter_epoch;
static uint8_t timing_domain_seen;
static void invalidate_gnss_source(unsigned i)
{
  upgrades[i].count=0U;aid_pending[i]=preserved_reject[i]=0U;
  if(have_anchor && accepted_id==i)correction_level=FUSION_AID_NONE;
  if(recovering && recovery_source==i)nav.recovery_count=0U;
}
static void invalidate_gnss_observations(void)
{
  correction_level=FUSION_AID_NONE;
  nav.recovery_count=0U;
  memset(upgrades,0,sizeof(upgrades));
  memset(aid_pending,0,sizeof(aid_pending));
  for(unsigned i=0;i<2;i++)observations[i].healthy=0U;
}

static uint32_t static_candidate_ms, moving_candidate_ms, drift_last_ms;
static uint8_t static_candidate, moving_candidate, stationary, static_hold, static_degraded;
static uint8_t drift_reject_count, integrity_reference_valid;
static float static_ref_east, static_ref_north, static_ref_hacc;
static uint8_t static_ref_rtk;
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
    nav.static_yaw_hold=0U;
    nav.stationary=nav.static_hold=0U;
    return;
  }
  if (still) {
    moving_candidate=0U;
    if (!stationary) {
      if (!static_candidate) { static_candidate=1U; static_candidate_ms=now; }
      if ((uint32_t)(now-static_candidate_ms)>=FUSION_STATIC_ENTER_MS) {
        stationary=1U; static_candidate=0U;
        /* Bounded aiding may still be converging from a weak initial fix.
         * Do not freeze its lagging prediction and then reject the very
         * admitted observation it is approaching. */
        if (have_anchor && integrity_reference_valid &&
            hypotf(pose.local_east_m-integrity_ref_east,pose.local_north_m-integrity_ref_north)<=
              fmaxf(FUSION_STATIC_GNSS_DRIFT_M,FUSION_DRIFT_HACC_SCALE*anchor.horizontal_accuracy_m)) {
          static_ref_east=integrity_ref_east; static_ref_north=integrity_ref_north;
          static_ref_hacc=anchor.horizontal_accuracy_m;static_ref_rtk=anchor.rtk_status;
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
  nav.static_yaw_hold=(uint8_t)(stationary && still);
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

/* Euler roll/pitch rotate body rates into yaw rate. The near-vertical
 * singularity is outside the supported ground-vehicle envelope. No gap is
 * integrated, and held raw data expire independently of the Euler stream. */
static float yaw_rate_dps(const imu_sample_t *imu)
{
  float cp=cosf(imu->euler_rad[1]);
  if (!imu->raw_valid || !isfinite(imu->gyro_rps[0]) ||
      !isfinite(imu->gyro_rps[1]) || !isfinite(imu->gyro_rps[2]) || fabsf(cp)<0.5F) return NAN;
  return FUSION_GYRO_YAW_TO_COMPASS_SIGN*RAD_TO_DEG*
      (imu->gyro_rps[1]*sinf(imu->euler_rad[0])+imu->gyro_rps[2]*cosf(imu->euler_rad[0]))/cp;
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
  if (!imu_continuous || !wheel.valid || wheel.timeout ||
      (wheel.source==WHEEL_SOURCE_PHYSICAL && wheel.direction_mismatch) ||
      wheel.slip_suspected || (now-wheel.timestamp_ms)>FUSION_WHEEL_MAX_AGE_MS ||
      !isfinite(wheel.vehicle_speed_mps) || fabsf(wheel.vehicle_speed_mps)<FUSION_COURSE_MIN_SPEED_MPS ||
      fabsf(wheel.vehicle_speed_mps)>FUSION_MAX_WHEEL_SPEED_MPS ||
      !out.imu.raw_valid || (now-out.imu.raw_timestamp_ms)>FUSION_IMU_MAX_AGE_MS ||
      !isfinite(out.imu.gyro_rps[2]) || fabsf(out.imu.gyro_rps[2])>FUSION_COURSE_MAX_GYRO_RPS) {
    course_count=0U; return 0U;
  }
  uint8_t source=gnss_ok(&out.gnss_a,now)?0U:1U;
  const gnss_sample_t *g=source?&out.gnss_b:&out.gnss_a;
  /* Doppler course has its own speed, accuracy and temporal consistency
   * checks. Position recovery must not block the heading aid needed to
   * correct the very yaw drift that caused the position innovation. */
  if (!gnss_ok(g,now) || g->horizontal_accuracy_m>FUSION_AID_NORMAL_HACC_M) return 0U;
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
      fabsf(shortest_deg(candidate-course_compass_deg-shortest_deg(imu_deg-course_imu_deg)))>FUSION_COURSE_MAX_ERROR_DEG)) course_count=0U;
  course_source=source;course_ms=g->timestamp_ms;
  course_compass_deg=candidate;course_imu_deg=imu_deg;
  if (course_count<FUSION_COURSE_ALIGN_FIXES)course_count++;
  if (course_count<FUSION_COURSE_ALIGN_FIXES)return 0U;
  float remaining_error=0.0F;
  if (aligned && nav.heading_alignment_source!=3U) {
    float error=shortest_deg(candidate-compass_deg);
    /* Coherent signed-motion course can recover accumulated yaw drift while
     * driving. Keep the existing one-degree per-epoch bound and advertise
     * an unreliable absolute reference until the residual has converged. */
    float correction=fmaxf(-1.0F,fminf(1.0F,0.05F*error));
    compass_deg=wrap_deg(compass_deg+correction);remaining_error=error-correction;
  } else compass_deg=candidate;
  aligned=1U;nav.heading_alignment_source=2U;
  have_heading_aid=1U;heading_aid_good=(uint8_t)(fabsf(remaining_error)<=FUSION_COURSE_MAX_ERROR_DEG);
  heading_aid_ms=g->timestamp_ms;
  return 1U;
}

static void update_heading(uint32_t now, uint8_t imu_ok, uint8_t time_ok, uint32_t debug_mask)
{
  const zed_f9p_stats_t *dual = zed_f9p_stats(F9P_B);
  uint8_t dual_ok = (uint8_t)(zed_f9p_heading_is_fresh(F9P_B, now) &&
      dual->rel_acc_heading_1e5deg<=FUSION_DUAL_MAX_ACCURACY_1E5DEG &&
      !(debug_mask & FUSION_DEBUG_MASK_HEADING));
  uint8_t new_dual = (uint8_t)(dual_ok &&
      (!have_dual || last_dual_ms != dual->last_valid_tick_ms));
  uint8_t imu_continuous = (uint8_t)(imu_ok && previous_imu_ok && time_ok);
  /* A driver/source rebuild retires the old cached dual alignment. Only an
   * independently new epoch after that fence can restore an absolute aid. */
  if(imu_epoch_recovery_pending) {
    if(new_dual && imu_continuous)imu_epoch_recovery_pending=0U;
    else dual_ok=new_dual=0U;
  }
  float imu_deg = imu_ok ? wrap_deg(out.imu.euler_rad[2] * RAD_TO_DEG) : 0.0F;
  float target = wrap_deg((float)dual->last_valid_vehicle_heading_1e5deg * 1.0e-5F);
  float raw_target=target;
  if(dual_ok && aligned && imu_continuous) {
    uint64_t tick;double de,dn,dg;
    int timed=delayed_delta(1,dual->last_valid_itow_ms,&tick,&de,&dn,&dg);
    if(timed<0)dual_ok=new_dual=0;
    else if(timed>0)target=wrap_deg(target+(float)dg);
  }

  /* Train from raw gyro increments and distinct receiver epochs, never from
   * the already corrected compass or wheel-derived displacement. Processing
   * delay is bounded here; receiver/IMU UTC alignment is not claimed. */
  if (!dual_ok || !imu_continuous) fusion_gyro_calibration_break(&gyro_calibration);
  if (new_dual) fusion_gyro_calibration_observe(&gyro_calibration,
      dual->last_valid_tick_ms, raw_gyro_motion_deg, target,
      dual->last_valid_baseline_mm, dual->rel_acc_heading_1e5deg,
      (uint8_t)(dual->last_valid_carr==2U),
      (uint8_t)(imu_continuous && (uint32_t)(now-dual->last_valid_tick_ms)<=30U &&
          dual->last_valid_baseline_mm>=ZED_F9P_VEHICLE_BASELINE_MIN_MM &&
          dual->last_valid_baseline_mm<=ZED_F9P_VEHICLE_BASELINE_MAX_MM));

  heading_imu_deg = imu_deg;
  heading_dual_deg = raw_target;
  heading_dual_valid = dual_ok;
  nav.dual_heading_accuracy_deg=dual->relpos_last_valid_count ?
      (float)dual->rel_acc_heading_1e5deg*1e-5F : NAN;
  heading_dual_carr = dual->last_valid_carr;
  heading_dual_age_ms = dual->relpos_last_valid_count == 0U ? UINT32_MAX :
      now - dual->last_valid_tick_ms;
  heading_error_deg = 0.0F;
  heading_propagation_step_deg=0.0F;
  pose.heading_valid = 0U;
  pose.fused_heading_valid = 0U;
  heading_source = "UNALIGNED";

  /* An unobserved IMU interval cannot be reconstructed from held yaw. */
  if (!imu_continuous) {aligned=heading_aid_good=0U;nav.heading_alignment_source=0U;nav.heading_recovery=0U;}
  if (!dual_ok) nav.heading_recovery=0U;
  if (aligned && imu_continuous) {
    if (!nav.static_yaw_hold) {
      heading_propagation_step_deg=gyro_step_deg;
      compass_deg = wrap_deg(compass_deg + gyro_step_deg);
    }
    pose.heading_valid = 1U;
    heading_source = "IMU_ALIGNED";
  }
  if (dual_ok) {
    if ((!aligned || nav.heading_alignment_source==3U) && !manual_initial_reference_pending) {
      compass_deg = target;
      /* After an IMU gap, a cached pre-gap dual sample cannot realign DR. */
      aligned = (uint8_t)(imu_ok && new_dual);
      if(aligned) {
        nav.heading_alignment_source=1U;
        have_heading_aid=heading_aid_good=1U;heading_aid_ms=dual->last_valid_tick_ms;
      }
      pose.heading_valid = 1U;
      heading_source = "DUAL_GNSS";
    } else if (new_dual) {
      float correction;
      heading_error_deg = shortest_deg(target - compass_deg);
      /* A manual coarse reference is superseded only by distinct coherent
       * dual epochs plus dwell, even when the angular difference is small. */
      if (!manual_initial_reference_pending && nav.heading_alignment_source!=4U &&
          fabsf(heading_error_deg) <= FUSION_HEADING_INNOVATION_MAX_DEG) {
        correction = heading_error_deg * (dual->last_valid_carr == 2U ? 0.35F : 0.12F);
        /* Bound a measurement correction independently of loop frequency. */
        if (correction > FUSION_HEADING_CORRECTION_MAX_DEG) correction = FUSION_HEADING_CORRECTION_MAX_DEG;
        if (correction < -FUSION_HEADING_CORRECTION_MAX_DEG) correction = -FUSION_HEADING_CORRECTION_MAX_DEG;
        compass_deg = wrap_deg(compass_deg + correction);
        heading_source = "DUAL_GNSS";
        nav.heading_recovery=0U;have_heading_aid=1U;heading_aid_ms=dual->last_valid_tick_ms;
        heading_aid_good=(uint8_t)(fabsf(heading_error_deg-correction)<=FUSION_COURSE_MAX_ERROR_DEG);
      } else {
        nav.rejected_heading++;heading_aid_good=0U;
        /* Validate an absolute-heading offset against IMU increments, so
         * real turns do not reset recovery. Distinct coherent epochs plus
         * dwell are required in motion as well as at rest. */
        if (imu_continuous) {
          float reference=wrap_deg(target-gyro_motion_deg);
          if (!nav.heading_recovery ||
              (uint32_t)(dual->last_valid_tick_ms-last_dual_ms)>FUSION_GNSS_RECOVERY_MAX_GAP_MS ||
              fabsf(shortest_deg(reference-heading_recovery_target))>FUSION_HEADING_RECOVERY_SPREAD_DEG) {
            nav.heading_recovery=0U;heading_recovery_started_ms=dual->last_valid_tick_ms;
            heading_recovery_target=reference;
          }
          if (nav.heading_recovery<FUSION_HEADING_RECOVERY_FIXES) nav.heading_recovery++;
          if (nav.heading_recovery>=FUSION_HEADING_RECOVERY_FIXES &&
              (uint32_t)(dual->last_valid_tick_ms-heading_recovery_started_ms)>=FUSION_HEADING_RECOVERY_DWELL_MS) {
            if (nav.static_yaw_hold && nav.heading_alignment_source!=4U && !manual_initial_reference_pending) {
              compass_deg=target;nav.heading_recovery=0U;heading_aid_good=1U;
              nav.continuous=previous_nav_ok=0U;
              heading_source="DUAL_REALIGNED";
            } else {
              float elapsed=fminf(1.0F,(float)(dual->last_valid_tick_ms-last_dual_ms)*0.001F);
              float bound=FUSION_HEADING_RECOVERY_RATE_DPS*elapsed;
              float correction=fmaxf(-bound,fminf(bound,heading_error_deg));
              compass_deg=wrap_deg(compass_deg+correction);
              heading_aid_good=(uint8_t)(fabsf(heading_error_deg-correction)<=FUSION_COURSE_MAX_ERROR_DEG);
              heading_source="DUAL_RECOVERING";
            }
            /* Keep manual provenance while its residual is still large, so
             * a later stationary epoch cannot jump past the bounded handover. */
            if ((!manual_initial_reference_pending && nav.heading_alignment_source!=4U) || heading_aid_good)
              nav.heading_alignment_source=1U;
            have_heading_aid=1U;
            heading_aid_ms=dual->last_valid_tick_ms;
          }
        }
      }
    }
    last_dual_ms = dual->last_valid_tick_ms;
    have_dual = 1U;
  }
  /* Single-receiver course must not replace the initial mounting reference
   * before the requested trustworthy dual-antenna handover. */
  if (!dual_ok && !manual_initial_reference_pending && nav.heading_alignment_source!=4U && bootstrap_course(now,imu_continuous,gyro_motion_deg)) {
    pose.heading_valid=1U;heading_source="COURSE_INIT";
  }
  /* Stationary initialization must provide a best-effort heading even before
   * absolute alignment. Raw IMU yaw establishes a provisional compass reference. */
  if (!aligned && imu_ok && !dual_ok) {
    /* Following an unknown interval or a sensor reset, retain the last
     * compass estimate and rebase the new IMU reference. Unknown motion is
     * signalled by continuous=0 and provisional alignment, never integrated. */
    uint8_t initial=(uint8_t)!(pose.estimate_flags & FUSION_ESTIMATE_HEADING);
    if(initial && FUSION_MANUAL_HEADING_ENABLE)manual_initial_reference_pending=1U;
    if (initial) compass_deg=wrap_deg(FUSION_IMU_YAW_TO_COMPASS_SIGN*imu_deg+
        (FUSION_MANUAL_HEADING_ENABLE ? FUSION_MANUAL_HEADING_OFFSET_DEG : 0.0F));
    aligned=1U;nav.heading_alignment_source=(uint8_t)(initial && FUSION_MANUAL_HEADING_ENABLE ? 4U : 3U);
    pose.heading_valid=1U;heading_source="IMU_INITIAL";
  }
  if (aligned && nav.heading_alignment_source==3U && pose.heading_valid)
    heading_source="IMU_PROVISIONAL";
  if (aligned && nav.heading_alignment_source==4U && pose.heading_valid)
    heading_source="IMU_MANUAL_COARSE";
  if (pose.heading_valid) {
    pose.yaw = compass_deg * DEG_TO_RAD;
    pose.estimate_flags |= FUSION_ESTIMATE_HEADING;
    if(imu_ok)heading_offset_deg=shortest_deg(compass_deg-FUSION_IMU_YAW_TO_COMPASS_SIGN*imu_deg);
  }
  pose.fused_heading_valid = pose.heading_valid;
  previous_imu_deg = imu_deg;
  previous_imu_ok = imu_ok;
  nav.heading_aligned = aligned;
  nav.imu_yaw_bias_deg=pose.heading_valid ? heading_offset_deg : NAN;
  nav.manual_heading_error_deg=nav.heading_alignment_source==4U ?
      FUSION_MANUAL_HEADING_REFERENCE_ERROR_DEG : NAN;
  if(nav.heading_alignment_source==1U && heading_aid_good)manual_initial_reference_pending=0U;
  nav.heading_aid_age_ms=have_heading_aid ? now-heading_aid_ms : UINT32_MAX;
  nav.heading_reference_valid=(uint8_t)(pose.heading_valid && aligned && heading_aid_good &&
      nav.heading_alignment_source!=3U && nav.heading_alignment_source!=4U &&
      nav.heading_aid_age_ms<=FUSION_HEADING_REFERENCE_MAX_AGE_MS);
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
                                     uint32_t now, float east, float north, uint8_t preserve_current)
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
  /* A bounded correction can deliberately leave the output far from the
   * accepted fix. Check displacement from that admitted observation as well:
   * the lagging output must not veto every subsequent coherent correction. */
  if (integrity_reference_valid && nav.continuous) {
    float observation_error=hypotf(east-integrity_ref_east-integrity_east+integrity_ref_dr_east,
                                  north-integrity_ref_north-integrity_north+integrity_ref_dr_north);
    innovation=fminf(innovation,observation_error);
  }
  far = (uint8_t)(innovation > limit);
  /* Static recovery has already passed its own held-reference gate. Reusing
   * the earlier moving integrity reference here can permanently reject a fix
   * near the CURRENT static anchor after a legitimate GNSS correction. */
  if (!static_hold && !recovering && !nav.limit_exceeded && !far && integrity_reference_valid && nav.continuous) {
    float expected_east=integrity_ref_east+integrity_east-integrity_ref_dr_east;
    float expected_north=integrity_ref_north+integrity_north-integrity_ref_dr_north;
    float err=hypotf(east-expected_east,north-expected_north);
    float gate=fmaxf(FUSION_DRIFT_MIN_GATE_M,
        FUSION_DRIFT_HACC_SCALE*(anchor.horizontal_accuracy_m+g->horizontal_accuracy_m))+
        FUSION_DRIFT_DISTANCE_SCALE*hypotf(integrity_east-integrity_ref_dr_east,
                                           integrity_north-integrity_ref_dr_north);
    if (err>gate) {
      /* Reject the alternate observation, not a still-fresh admitted source. */
      if (preserve_current) {nav.rejected_gnss++;return CANDIDATE_REJECT;}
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
  if (far && nav.continuous && !nav.limit_exceeded) {
    if (preserve_current) {nav.rejected_gnss++;return CANDIDATE_REJECT;}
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
      uint8_t speed_observed=(uint8_t)(wheel.valid && !wheel.timeout && !wheel.slip_suspected &&
          (uint32_t)(now-wheel.timestamp_ms)<=FUSION_WHEEL_MAX_AGE_MS &&
          isfinite(wheel.vehicle_speed_mps) && fabsf(wheel.vehicle_speed_mps)<=FUSION_MAX_WHEEL_SPEED_MPS);
      float speed_bound=speed_observed ? fabsf(wheel.vehicle_speed_mps) : FUSION_MAX_WHEEL_SPEED_MPS;
      float consistency=FUSION_GNSS_RECOVERY_MARGIN_M+speed_bound*(float)elapsed*0.001F;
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

static uint8_t sample_level(const gnss_sample_t *g)
{
  return (g->rtk_status==3U && g->horizontal_accuracy_m<=FUSION_AID_STRONG_HACC_M)
      ? FUSION_AID_STRONG : g->horizontal_accuracy_m<=FUSION_AID_NORMAL_HACC_M
      ? FUSION_AID_NORMAL : FUSION_AID_WEAK;
}

static uint8_t confirm_reference_upgrade(const gnss_sample_t *g, uint8_t source,
                                         float east, float north, uint32_t now, uint8_t motion_ok)
{
  reference_upgrade_t *u=&upgrades[source];
  /* A held coordinate retains its original quality. Accepted noise samples
   * update reported hAcc, but do not make that frozen coordinate more precise. */
  float reference_hacc=static_hold?static_ref_hacc:anchor.horizontal_accuracy_m;
  uint8_t reference_rtk=static_hold?static_ref_rtk:anchor.rtk_status;
  uint8_t reference_level=(reference_rtk==3U && reference_hacc<=FUSION_AID_STRONG_HACC_M)
      ? FUSION_AID_STRONG : reference_hacc<=FUSION_AID_NORMAL_HACC_M
      ? FUSION_AID_NORMAL : FUSION_AID_WEAK;
  uint8_t better=(uint8_t)(aiding[source].level>reference_level ||
      (g->rtk_status>=reference_rtk && g->horizontal_accuracy_m>0.0F &&
       g->horizontal_accuracy_m<=FUSION_REFERENCE_PRECISE_HACC_M &&
       FUSION_REFERENCE_HACC_RATIO*g->horizontal_accuracy_m<=reference_hacc));
  if (!motion_ok || !nav.continuous || !have_anchor ||
      (uint32_t)(now-last_aiding_ms)<=FUSION_DR_MAX_AGE_MS ||
      !better || g->rtk_status<2U ||
      g->horizontal_accuracy_m>FUSION_AID_STRONG_HACC_M ||
      hypotf(east-pose.local_east_m,north-pose.local_north_m)>FUSION_GNSS_INNOVATION_MAX_M) {
    u->count=0U;return 0U;
  }
  if (u->count && g->timestamp_ms==u->last_ms) return 0U;
  /* Per-receiver confirmation cannot be reset by phased secondary epochs.
   * Subtract signed predicted travel, including reverse motion and turns. */
  float offset_east=east-integrity_east,offset_north=north-integrity_north;
  if (!u->count ||
      (uint32_t)(g->timestamp_ms-u->last_ms)>FUSION_GNSS_RECOVERY_MAX_GAP_MS ||
      hypotf(offset_east-u->east,offset_north-u->north)>FUSION_REFERENCE_UPGRADE_SPREAD_M) {
    u->count=0U;u->started_ms=g->timestamp_ms;
    u->east=offset_east;u->north=offset_north;
  }
  u->last_ms=g->timestamp_ms;
  if (u->count<FUSION_REFERENCE_UPGRADE_FIXES) u->count++;
  return (uint8_t)(u->count>=FUSION_REFERENCE_UPGRADE_FIXES &&
      (uint32_t)(g->timestamp_ms-u->started_ms)>=FUSION_REFERENCE_UPGRADE_DWELL_MS);
}

static uint8_t update_gnss(uint32_t now, uint8_t raw_a_ok, uint8_t raw_b_ok, uint8_t motion_ok)
{
  gnss_sample_t transported[2]={out.gnss_a,out.gnss_b};
  uint64_t measurement_ticks[2]={0,0};uint8_t measurement_valid[2]={0,0};
  uint8_t raw_ok[2]={raw_a_ok,raw_b_ok},inspect[2]={0,0};
  for(unsigned i=0;i<2;i++) {
    const gnss_sample_t *g=&transported[i];gnss_observation_t *o=&observations[i];
    uint8_t cached=(uint8_t)(o->seen && o->source_epoch==g->source_epoch &&
        o->sequence==g->source_sequence && o->timestamp_ms==g->timestamp_ms && o->itow_ms==g->itow_ms);
    uint8_t examined=(uint8_t)(cached && have_examined[i] && examined_ms[i]==g->timestamp_ms);
    if(!cached) {
      uint8_t changed=(uint8_t)(o->seen && o->source_epoch!=g->source_epoch);
      uint8_t ordered=(uint8_t)(!g->source_sequence || g->itow_ms<604800000U);
      if(o->seen && !changed) {
        if(o->order_sequence) {
          uint32_t delta=(g->itow_ms+604800000U-o->order_itow_ms)%604800000U;
          ordered=(uint8_t)(g->itow_ms<604800000U &&
              g->source_sequence>o->order_sequence && delta && delta<302400000U);
        } else ordered=(uint8_t)(ordered && (int32_t)(g->timestamp_ms-o->order_timestamp_ms)>0);
      }
      if(changed)have_examined[i]=0U;
      if(changed || !ordered) {
        invalidate_gnss_source(i);
        if(have_anchor && accepted_id==i)start_recovery();
      }
      o->source_epoch=g->source_epoch;o->timestamp_ms=g->timestamp_ms;
      o->itow_ms=g->itow_ms;o->sequence=g->source_sequence;o->seen=1U;o->healthy=0U;
      if(ordered) {
        o->order_sequence=g->source_sequence;o->order_timestamp_ms=g->timestamp_ms;
        o->order_itow_ms=g->itow_ms;
      }
      if(!ordered) {nav.rejected_gnss++;raw_ok[i]=0U;continue;}
    }
    if(!raw_ok[i]) {o->healthy=0U;invalidate_gnss_source(i);continue;}
    if(cached && !o->healthy) {raw_ok[i]=0U;continue;}
    /* No correction or confirmation is derived twice from an inspected
     * independent observation. Its source remains fresh by the original
     * receiver health rule, even after its interpolation window expires. */
    if(examined && !aid_pending[i])continue;
    double de=0,dn=0,dg=0;
    int timed=delayed_delta(i,g->itow_ms,&measurement_ticks[i],&de,&dn,&dg);
    if(timed>0 && g->receive_time_valid && measurement_ticks[i]>g->receive_tick_us)timed=-1;
    if(pose.timing.evaluation_time_valid && g->receive_time_valid &&
        g->receive_tick_us>pose.timing.evaluation_tick_us)timed=-1;
    if(timed<0) {
      aid_pending[i]=0U;
      if(!examined) {
        /* A genuinely new/uninspected unusable epoch invalidates this
         * receiver's confirmation. A cached pending epoch merely expires;
         * it cannot be reused as a correction or manufacture another fix. */
        o->healthy=0U;raw_ok[i]=0U;invalidate_gnss_source(i);nav.rejected_gnss++;
      }
      continue;
    }
    o->healthy=1U;inspect[i]=1U;
    if(timed>0) {
      double latitude=nav.origin_valid?nav.origin_latitude_deg:g->latitude_deg;
      double longitude=nav.origin_valid?nav.origin_longitude_deg:g->longitude_deg;
      double e,n;Fusion_Dr_Wgs84ToEnu(latitude,longitude,g->latitude_deg,g->longitude_deg,&e,&n);
      Fusion_Dr_EnuToWgs84(latitude,longitude,e+de,n+dn,
        &transported[i].latitude_deg,&transported[i].longitude_deg);
      measurement_valid[i]=1;
    }
  }
  raw_a_ok=raw_ok[0];raw_b_ok=raw_ok[1];
  const gnss_sample_t *samples[2]={&transported[0],&transported[1]};
  uint8_t selected=(uint8_t)(have_anchor && raw_ok[accepted_id] ? accepted_id : raw_a_ok ? 0U : 1U);
  /* Confirmed quality wins over arrival order. Equal quality stays on the
   * accepted/recovery receiver; a weaker secondary cannot inspect its epoch
   * through a duplicate primary and poison global integrity state. */
  uint8_t confirming=(uint8_t)(recovering && nav.recovery_count && raw_ok[recovery_source]);
  if (confirming) selected=recovery_source;
  if (!confirming && raw_ok[selected^1U] && aiding[selected^1U].level>aiding[selected].level) {
    double e=0.0,n=0.0;
    if (nav.origin_valid) Fusion_Dr_Wgs84ToEnu(nav.origin_latitude_deg,nav.origin_longitude_deg,
        samples[selected^1U]->latitude_deg,samples[selected^1U]->longitude_deg,&e,&n);
    /* A declared quality upgrade cannot defeat the outer jump bound while
     * another usable receiver is present. Coherent fallback keeps priority. */
    if (!have_anchor || hypotf((float)e-pose.local_east_m,(float)n-pose.local_north_m)<=
        FUSION_GNSS_INNOVATION_MAX_M) selected^=1U;
  }
  if (!motion_ok || !nav.continuous) memset(upgrades,0,sizeof(upgrades));
  if (!raw_a_ok) upgrades[0].count=0U;
  if (!raw_b_ok) upgrades[1].count=0U;
  nav.aiding_level=aiding[selected].level;nav.aiding_target=aiding[selected].target;
  nav.aiding_interval_ms=fusion_aiding_interval(nav.aiding_level);
  pose.gnss_a_valid=pose.gnss_b_valid=0U;
  if (!raw_a_ok && !raw_b_ok) {
    if (have_anchor) start_recovery();
    return 0U;
  }
  if (have_anchor && (!raw_ok[accepted_id] || (pose.timing.evaluation_time_valid && !nav.continuous))) start_recovery();
  uint8_t current_ok=(uint8_t)(have_anchor && (!pose.timing.evaluation_time_valid || nav.continuous) && raw_ok[accepted_id] && !recovering &&
      (uint32_t)(now-last_aiding_ms)<=FUSION_GNSS_MAX_AGE_MS);
  /* A deliberate weak-aid interval is not an outage. Recovery confirmation is
   * required after invalid input/integrity loss, not between scheduled aids. */
  for (uint8_t attempt=0U;attempt<2U;++attempt,selected^=1U) {
    const gnss_sample_t *g=samples[selected];
    if (!raw_ok[selected]) continue;
    if (have_examined[selected] && examined_ms[selected]==g->timestamp_ms) {
      /* A rejected cached alternate cannot hide a newly arrived primary. */
      if (preserved_reject[selected]) continue;
      uint8_t due=(uint8_t)(aid_pending[selected] &&
          (uint32_t)(now-last_correction_ms)>=fusion_aiding_interval(aiding[selected].level));
      if (!due) {
        if ((recovering && nav.recovery_count && recovery_source==selected) || current_ok ||
            (!confirming && raw_ok[selected^1U] && aiding[selected].level>aiding[selected^1U].level &&
             sample_level(g)>sample_level(samples[selected^1U]))) break;
        continue;
      }
    }
    if(!inspect[selected])continue;
    aid_pending[selected]=preserved_reject[selected]=0U;
    examined_ms[selected]=g->timestamp_ms;have_examined[selected]=1U;
    double e=0.0,n=0.0;
    if (nav.origin_valid) Fusion_Dr_Wgs84ToEnu(nav.origin_latitude_deg,nav.origin_longitude_deg,
        g->latitude_deg,g->longitude_deg,&e,&n);
    uint8_t reference_upgrade=confirm_reference_upgrade(g,selected,(float)e,(float)n,now,motion_ok);
    uint8_t preserve_current=(uint8_t)(current_ok && selected!=accepted_id);
    if (static_hold && have_anchor && !reference_upgrade) {
      float noise=FUSION_DRIFT_HACC_SCALE*hypotf(anchor.horizontal_accuracy_m,g->horizontal_accuracy_m);
      float gate=fmaxf(FUSION_STATIC_GNSS_DRIFT_M,noise);
      float drift=hypotf((float)e-static_ref_east,(float)n-static_ref_north);
      if (drift>gate) {
          /* A better declared carrier class alone cannot invalidate coherent
           * primary aiding. Its own stale/invalid/inconsistent epoch still
           * revokes it through the normal path and enables real fallback. */
          if (preserve_current) {preserved_reject[selected]=1U;nav.rejected_gnss++;continue;}
          if (drift_reject_count<255U) drift_reject_count++;
          nav.drift_reject_count=drift_reject_count;
          if (drift>fmaxf(FUSION_STATIC_HARD_JUMP_M,2.0F*noise) ||
              drift_reject_count>=FUSION_DRIFT_REJECT_COUNT) {
            static_degraded=nav.static_degraded=1U;nav.rejected_gnss++;start_recovery();
          }
          current_ok=0U;
          if (raw_ok[selected^1U] && aiding[selected].level>aiding[selected^1U].level &&
              sample_level(g)>sample_level(samples[selected^1U])) break;
          continue;
      }
      drift_reject_count=nav.drift_reject_count=0U;
    }
    /* A/B switching cannot bypass the global correction interval. Every new
     * epoch is inspected for integrity even when no correction is scheduled. */
    uint8_t decision=reference_upgrade ? CANDIDATE_ACCEPT :
        candidate_acceptable(g,selected,now,(float)e,(float)n,preserve_current);
    if (decision==CANDIDATE_REJECT) {
      if (preserve_current) preserved_reject[selected]=1U;
      else current_ok=0U;
      continue;
    }
    if (decision==CANDIDATE_WAIT) {current_ok=0U;break;}
    uint32_t interval=fusion_aiding_interval(aiding[selected].level);
    if (have_anchor && !recovering && (uint32_t)(now-last_correction_ms)<interval) {
      /* Keep only this already-inspected latest observation until the local
       * correction deadline. Recheck freshness/integrity once due; arrival
       * jitter must not consume a 1Hz fix just before its 1s deadline. */
      aid_pending[selected]=1U;break;
    }
    uint8_t reinitialize=(uint8_t)(!have_anchor || !nav.continuous);
    if (reference_upgrade) static_hold=nav.static_hold=0U;
    if (!nav.origin_valid) {
      nav.origin_latitude_deg=g->latitude_deg;nav.origin_longitude_deg=g->longitude_deg;
      nav.origin_valid=1U;
    }
    if (reinitialize) {
      if (have_anchor) nav.reanchors++;
      pose.local_east_m=(float)e;pose.local_north_m=(float)n;
    }
    /* Store one immutable admitted reference. Only the 100Hz consumer below
     * moves a continuous estimate; receiving a fix never spends elapsed
     * backlog or creates a position jump. */
    correction_level=static_hold ? FUSION_AID_NONE : aiding[selected].level;
    /* Compare the NEXT observation's displacement with the intervening wheel
     * motion. An indefinitely old DR reference is not independent truth: it
     * would eventually reject every good GNSS correction of IMU yaw drift.
     * Recovery still needs coherent epochs and the outer jump gate; static
     * integrity uses its separate held reference and never follows drift. */
    integrity_ref_east=(float)e;integrity_ref_north=(float)n;
    integrity_ref_dr_east=integrity_east;integrity_ref_dr_north=integrity_north;
    integrity_reference_valid=1U;drift_reject_count=0U;
    if (!static_hold || reinitialize) {
      anchor=*g;anchor_east=(float)e;anchor_north=(float)n;
      pose.altitude=g->height_m;
    } else {
      /* Static coordinates and their reference epoch remain held. Observation
       * aiding age is independent, and obeys the same quality-rate policy. */
      anchor.horizontal_accuracy_m=g->horizontal_accuracy_m;anchor.rtk_status=g->rtk_status;
    }
    last_gnss_input=receive_input(selected?11:10,g->source_epoch,g->source_sequence,
      g->receive_tick_us,g->receive_time_valid);
    if(measurement_valid[selected]) {
      last_gnss_input.event=9;last_gnss_input.event_tick_us=measurement_ticks[selected];
      last_gnss_input.event_time_valid=1;
    }
    last_aiding_ms=g->timestamp_ms;last_correction_ms=now;nav.position_corrections++;
    memset(aid_pending,0,sizeof(aid_pending));
    accepted_id=selected;have_anchor=1U;
    memset(upgrades,0,sizeof(upgrades));
    pose.estimate_flags|=FUSION_ESTIMATE_GEODETIC|FUSION_ESTIMATE_LOCAL|FUSION_ESTIMATE_GNSS_ACCURACY;
    if (stationary && hypotf(pose.local_east_m-(float)e,pose.local_north_m-(float)n)<=
        fmaxf(FUSION_STATIC_GNSS_DRIFT_M,FUSION_DRIFT_HACC_SCALE*g->horizontal_accuracy_m)) {
      if (!static_hold || reinitialize) {
        static_ref_hacc=g->horizontal_accuracy_m;static_ref_rtk=g->rtk_status;
        static_ref_east=(float)e;static_ref_north=(float)n;
      }
      static_hold=nav.static_hold=1U;
    }
    recovering=recovery_far=static_degraded=nav.static_degraded=0U;
    nav.recovery_count=0U;nav.dr_distance_m=0.0F;nav.continuous=1U;
    nav.aiding_level=aiding[selected].level;nav.aiding_target=aiding[selected].target;
    nav.aiding_interval_ms=interval;
    current_ok=1U;break;
  }
  if (recovering) current_ok=0U;
  if (current_ok) {
    pose.gnss_a_valid=(uint8_t)(accepted_id==0U);pose.gnss_b_valid=(uint8_t)(accepted_id==1U);
    pose.fix_type=anchor.rtk_status;
    /* Diagnostics describe the admitted receiver, not a higher-quality
     * alternate whose spatial observation was just rejected. */
    nav.aiding_level=aiding[accepted_id].level;nav.aiding_target=aiding[accepted_id].target;
    nav.aiding_interval_ms=fusion_aiding_interval(nav.aiding_level);
  }
  return current_ok;
}

void fusion_pipeline_init(void)
{
  fusion_history_init(&timing_history);evaluation_clock=0;gnss_measurement_clock=0;
  memset(observations,0,sizeof(observations));timing_domain_seen=0;timing_counter_epoch=0;
  timing_motion_east=timing_motion_north=timing_gyro_deg=corrected_turn_total_deg=0;
  observed_raw_compass_rate_dps=observed_corrected_rate_dps=NAN;heading_propagation_step_deg=0;
  pose_sequence=0;origin_epoch++;
  memset(&last_gnss_input,0,sizeof(last_gnss_input));
  memset(&out, 0, sizeof(out));
  memset(&pose, 0, sizeof(pose));
  memset(&wheel, 0, sizeof(wheel));
  memset(&nav, 0, sizeof(nav));
  nav.position_reference_residual_m=INFINITY;
  memset(aiding,0,sizeof(aiding));correction_level=FUSION_AID_NONE;previous_imu_ms=0U;
  gyro_motion_deg=gyro_step_deg=raw_gyro_motion_deg=0.0F;
  fusion_gyro_calibration_init(&gyro_calibration);
  have_heading_aid=heading_aid_good=0U;heading_aid_ms=heading_recovery_started_ms=0U;
  heading_recovery_target=0.0F;nav.heading_aid_age_ms=UINT32_MAX;nav.dual_heading_accuracy_deg=NAN;
  nav.imu_yaw_bias_deg=nav.manual_heading_error_deg=NAN;
  memset(&anchor, 0, sizeof(anchor));
  memset(examined_ms, 0, sizeof(examined_ms));
  memset(have_examined, 0, sizeof(have_examined));
  memset(aid_pending,0,sizeof(aid_pending));memset(preserved_reject,0,sizeof(preserved_reject));
  last_step_ms = last_dual_ms = recovery_last_ms = last_aiding_ms = last_correction_ms = 0U;
  course_count=course_source=0U;course_ms=0U;course_compass_deg=course_imu_deg=0.0F;
  have_step = previous_wheel_ok = previous_nav_ok = previous_imu_ok = 0U;
  imu_source_epoch=0;imu_domain_seen=imu_epoch_recovery_pending=manual_initial_reference_pending=0U;
  aligned = have_dual = have_anchor = accepted_id = recovering = 0U;
  recovery_source = recovery_far = 0U;
  memset(upgrades,0,sizeof(upgrades));
  previous_speed = previous_east_speed = previous_north_speed = 0.0F;
  previous_imu_deg = compass_deg = heading_offset_deg = anchor_east = anchor_north = 0.0F;
  recovery_east = recovery_north = 0.0F;
  static_candidate_ms=moving_candidate_ms=drift_last_ms=0U;
  static_candidate=moving_candidate=stationary=static_hold=static_degraded=0U;
  drift_reject_count=integrity_reference_valid=0U;
  static_ref_east=static_ref_north=static_ref_hacc=0.0F;static_ref_rtk=0U;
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
  pose.timing=(fusion_timing_snapshot_t){0};
  if(evaluation_clock)evaluation_clock(&pose.timing);
  if(pose.timing.evaluation_time_valid) {
    if(timing_domain_seen && timing_counter_epoch!=pose.timing.counter_epoch) {
      fusion_history_init(&timing_history);invalidate_gnss_observations();
      memset(&last_gnss_input,0,sizeof(last_gnss_input));
      if(have_anchor)start_recovery();
    }
    timing_counter_epoch=pose.timing.counter_epoch;timing_domain_seen=1U;
  }
  pose.timing.pose_sequence=++pose_sequence;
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
  if(imu_domain_seen && out.imu.source_epoch!=imu_source_epoch) {
    /* UART recovery can finish within the freshness window. Fresh flags alone
     * cannot prove continuity across a new sensor namespace. Equality detects
     * uint32 epoch wrap (including zero) without guessing epoch order. */
    previous_imu_ok=previous_nav_ok=0U;
    aligned=heading_aid_good=have_heading_aid=0U;
    nav.continuous=0U;nav.heading_reference_valid=0U;nav.heading_recovery=0U;
    stationary=static_candidate=moving_candidate=static_hold=static_degraded=0U;
    nav.stationary=nav.static_hold=nav.static_yaw_hold=nav.static_degraded=0U;
    drift_reject_count=nav.drift_reject_count=0U;
    course_count=0U;course_ms=0U;
    fusion_gyro_calibration_init(&gyro_calibration);
    fusion_history_init(&timing_history);invalidate_gnss_observations();
    integrity_reference_valid=0U;integrity_east=integrity_north=0;
    timing_motion_east=timing_motion_north=timing_gyro_deg=corrected_turn_total_deg=0;
    gyro_motion_deg=raw_gyro_motion_deg=0;
    const zed_f9p_stats_t *retired=zed_f9p_stats(F9P_B);
    last_dual_ms=retired->last_valid_tick_ms;have_dual=1U;imu_epoch_recovery_pending=1U;
    if(have_anchor)start_recovery();
  }
  imu_source_epoch=out.imu.source_epoch;imu_domain_seen=1U;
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
  float yaw_rate=imu_ok ? yaw_rate_dps(&out.imu) : NAN;
  observed_raw_compass_rate_dps=yaw_rate;
  imu_ok=(uint8_t)(imu_ok && out.imu.raw_valid &&
      (uint32_t)(now-out.imu.raw_timestamp_ms)<=FUSION_IMU_MAX_AGE_MS &&
      isfinite(yaw_rate) && fabsf(yaw_rate)<=FUSION_IMU_MAX_YAW_RATE_DPS+0.001F);
  if (!(imu_ok && previous_imu_ok && time_ok))
    fusion_gyro_calibration_init(&gyro_calibration);
  raw_gyro_motion_deg=wrap_deg(raw_gyro_motion_deg+
      ((imu_ok && previous_imu_ok && time_ok) ? yaw_rate*dt : 0.0F));
  float raw_timing_step=(imu_ok && previous_imu_ok && time_ok)?yaw_rate*dt:0.0F;
  yaw_rate=fusion_gyro_calibration_rate(&gyro_calibration,yaw_rate);
  observed_corrected_rate_dps=(imu_ok && previous_imu_ok && time_ok)?yaw_rate:NAN;
  gyro_step_deg=(imu_ok && previous_imu_ok && time_ok) ? yaw_rate*dt : 0.0F;
  corrected_turn_total_deg+=gyro_step_deg;
  gyro_motion_deg=wrap_deg(gyro_motion_deg+gyro_step_deg);
  timing_gyro_deg+=raw_timing_step;
  if (imu_ok && previous_imu_ok && out.imu.euler_timestamp_ms!=previous_imu_ms) {
    uint32_t sample_dt=out.imu.euler_timestamp_ms-previous_imu_ms;
    float delta=shortest_deg(out.imu.euler_rad[2]*RAD_TO_DEG-previous_imu_deg);
    if (sample_dt<=FUSION_IMU_MAX_AGE_MS && fabsf(delta)>
        FUSION_IMU_YAW_JUMP_MARGIN_DEG+FUSION_IMU_MAX_YAW_RATE_DPS*0.001F*(float)sample_dt) {
      /* A disturbed magnetic yaw is not a body rotation. Count the
       * rejected Euler increment; fresh physical rates remain usable. */
      nav.imu_yaw_rejects++;
    }
  }
  previous_imu_ms=out.imu.euler_timestamp_ms;
  fusion_aiding_observe(&aiding[0],&out.gnss_a,gnss_ok(&out.gnss_a,now),(uint8_t)!have_anchor);
  fusion_aiding_observe(&aiding[1],&out.gnss_b,gnss_ok(&out.gnss_b,now),(uint8_t)!have_anchor);
  wheel_ok = (uint8_t)(wheel.valid && !wheel.timeout &&
      (now - wheel.timestamp_ms) <= FUSION_WHEEL_MAX_AGE_MS &&
      isfinite(wheel.vehicle_speed_mps) && fabsf(wheel.vehicle_speed_mps) <= FUSION_MAX_WHEEL_SPEED_MPS);
  /* Direction disagreement belongs to the physical pair. A validated signed
   * CAN fallback must not inherit that unrelated physical fault. */
  wheel_nav_ok = (uint8_t)(wheel_ok &&
      !(wheel.source==WHEEL_SOURCE_PHYSICAL && wheel.direction_mismatch) && !wheel.slip_suspected);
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
  update_motion_state(now, imu_ok, wheel_nav_ok);
  if(pose.timing.evaluation_time_valid)fusion_history_push(&timing_history,
    pose.timing.evaluation_tick_us,timing_motion_east,timing_motion_north,timing_gyro_deg,
    origin_epoch,(uint8_t)(time_ok && previous_nav_ok && wheel_nav_ok && imu_ok));
  update_heading(now, imu_ok, time_ok, debug_mask);
  motion_ok = (uint8_t)(wheel_nav_ok && imu_ok && aligned && pose.heading_valid);
  if (motion_ok && !nav.static_yaw_hold) Fusion_Dr_Project(wheel.vehicle_speed_mps, pose.yaw, &ve, &vn);
  if (have_step) {
    if (time_ok && previous_nav_ok && motion_ok) {
      Fusion_Dr_Integrate(&pose.local_east_m, &pose.local_north_m,
          0.5F * (previous_east_speed + ve), 0.5F * (previous_north_speed + vn), dt);
      timing_motion_east+=0.5*(previous_east_speed+ve)*dt;
      timing_motion_north+=0.5*(previous_north_speed+vn)*dt;
      pose.estimate_flags |= FUSION_ESTIMATE_LOCAL;
      nav.dr_distance_m += 0.5F * (fabsf(previous_speed) + fabsf(wheel.vehicle_speed_mps)) * dt;
      if (integrity_reference_valid)
        Fusion_Dr_Integrate(&integrity_east,&integrity_north,
            0.5F*(previous_east_speed+ve),0.5F*(previous_north_speed+vn),dt);
    } else {
      /* Never resume after unobserved motion using the old anchor or carry
       * recovery/quality confirmation across this actual motion gap. This
       * is distinct from merely aging an inspected GNSS interpolation. */
      if(pose.timing.evaluation_time_valid)invalidate_gnss_observations();
      nav.continuous = 0U;
    }
  }
  if (wheel_ok && previous_wheel_ok && time_ok) {
    pose.wheel_distance_m = Fusion_WheelDistance_Step(pose.wheel_distance_m,
        0.5F * (fabsf(previous_speed) + fabsf(wheel.vehicle_speed_mps)), dt);
  }
  if(pose.timing.evaluation_time_valid)fusion_history_push(&timing_history,
    pose.timing.evaluation_tick_us,timing_motion_east,timing_motion_north,timing_gyro_deg,
    origin_epoch,(uint8_t)(time_ok && previous_nav_ok && motion_ok));
  good_gnss = update_gnss(now, gnss_ok(&out.gnss_a, now), gnss_ok(&out.gnss_b, now),motion_ok);
  if(correction_level && have_anchor && integrity_reference_valid) {
    /* Weak 10s aiding deliberately holds one target for its original nominal
     * interval; strong/normal use the original 1500ms receiver freshness.
     * Neither ongoing integration nor duplicate packets renew this lease. */
    uint32_t lease=fusion_aiding_interval(correction_level);
    if(lease<FUSION_GNSS_MAX_AGE_MS)lease=FUSION_GNSS_MAX_AGE_MS;
    if(!time_ok || !motion_ok || !nav.continuous ||
        (uint32_t)(now-last_aiding_ms)>lease)correction_level=FUSION_AID_NONE;
    else if(!static_hold) {
      float target_east=integrity_ref_east+integrity_east-integrity_ref_dr_east;
      float target_north=integrity_ref_north+integrity_north-integrity_ref_dr_north;
      fusion_aiding_correct(correction_level,elapsed_ms,target_east,target_north,
                            &pose.local_east_m,&pose.local_north_m);
    }
  }
  nav.dr_age_ms = have_anchor ? now - anchor.timestamp_ms : 0U;
  nav.aiding_age_ms = have_anchor ? now-last_aiding_ms : 0U;
  nav.limit_exceeded = (uint8_t)(have_anchor && (nav.aiding_age_ms > FUSION_DR_MAX_AGE_MS ||
      nav.dr_distance_m > FUSION_DR_MAX_DISTANCE_M));
  /* Admission starts bounded correction; it does not make a lagging
   * estimate an absolute position. Compare with the actual admitted GNSS
   * reference transported by subsequent continuous motion, never with the
   * bounded output itself. Output qualification cannot feed back into aiding,
   * motion history, recovery, reference selection or the correction budget. */
  nav.gnss_observation_admitted=good_gnss;
  nav.position_reference_residual_m=INFINITY;
  nav.position_reference_converged=0U;
  if(have_anchor && integrity_reference_valid && nav.continuous) {
    float reference_east=integrity_ref_east+integrity_east-integrity_ref_dr_east;
    float reference_north=integrity_ref_north+integrity_north-integrity_ref_dr_north;
    nav.position_reference_residual_m=hypotf(pose.local_east_m-reference_east,
                                             pose.local_north_m-reference_north);
    /* Reuse the existing minimum position innovation gate. This 5m policy
     * is not a GNSS accuracy claim or a verified total physical error bound. */
    nav.position_reference_converged=(uint8_t)(isfinite(nav.position_reference_residual_m) &&
        nav.position_reference_residual_m<=FUSION_GNSS_INNOVATION_MIN_M);
  }
  uint8_t qualified_gnss=(uint8_t)(good_gnss && nav.position_reference_converged);
  /* Keep numerical estimates and accepted observations while converging.
   * DR freshness still uses the original aiding age/distance/continuity. */
  nav.dr_active = (uint8_t)(!qualified_gnss && motion_ok && have_anchor);
  nav.position_source = qualified_gnss ? FUSION_POSITION_GNSS :
      nav.dr_active ? FUSION_POSITION_DR : FUSION_POSITION_NONE;
  pose.position_valid = (uint8_t)(nav.position_reference_converged &&
      (good_gnss || (nav.dr_active && nav.continuous && !nav.limit_exceeded)));
  pose.absolute_position_valid = qualified_gnss;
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
  if (!pose.velocity_vector_valid && good_gnss &&
      (uint32_t)(now-anchor.timestamp_ms)<=FUSION_GNSS_MAX_AGE_MS && anchor.velocity_vector_valid &&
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
  pose.mode = Fusion_SelectMode(qualified_gnss, imu_ok, wheel_ok);
  previous_speed = wheel_ok ? wheel.vehicle_speed_mps : 0.0F;
  previous_east_speed = ve;
  previous_north_speed = vn;
  previous_wheel_ok = wheel_ok;
  previous_nav_ok = motion_ok;
  last_step_ms = now;
  have_step = 1U;
  pose.timing.origin_epoch=origin_epoch;pose.timing.origin_valid=nav.origin_valid;
  pose.timing.origin_lat=nav.origin_latitude_deg;pose.timing.origin_lon=nav.origin_longitude_deg;
  pose.timing.continuous=nav.continuous;pose.timing.heading_reliable=nav.heading_reference_valid;
  if(imu_ok) {
    pose.timing.imu_raw=receive_input(20,out.imu.source_epoch,out.imu.raw_sequence,
      out.imu.raw_receive_tick_us,out.imu.raw_receive_time_valid);
    pose.timing.imu_euler=receive_input(21,out.imu.source_epoch,out.imu.euler_sequence,
      out.imu.euler_receive_tick_us,out.imu.euler_receive_time_valid);
  }
  if(wheel_ok)pose.timing.wheel=wheel.timing;
  pose.timing.gnss_aid=last_gnss_input;
  /* Current IMU wire lacks a sample clock/latency bound. Counter/TAI lock
   * cannot promote validated-packet timing into qualified sensor sampling. */
  pose.timing.input_time_qualified=0;pose.timing.input_uncertainty_known=0;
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

const fusion_gyro_calibration_t *fusion_gyro_calibration_diag(void)
{
  return &gyro_calibration;
}

void fusion_heading_observation(fusion_heading_observation_t *s)
{
  if(!s)return;
  const imu_sample_t *i=&out.imu;
  *s=(fusion_heading_observation_t){
    .timestamp_ms=pose.timestamp_ms,.source_epoch=i->source_epoch,.counter_epoch=pose.timing.counter_epoch,
    .raw_timestamp_ms=i->raw_timestamp_ms,.euler_timestamp_ms=i->euler_timestamp_ms,
    .pose_sequence=pose.timing.pose_sequence,.evaluation_tick_us=pose.timing.evaluation_tick_us,
    .raw_sequence=i->raw_sequence,.euler_sequence=i->euler_sequence,
    .raw_receive_tick_us=i->raw_receive_tick_us,.euler_receive_tick_us=i->euler_receive_tick_us,
    .evaluation_time_valid=pose.timing.evaluation_time_valid,.raw_valid=i->raw_valid,.euler_valid=i->euler_valid,
    .raw_receive_time_valid=i->raw_receive_time_valid,.euler_receive_time_valid=i->euler_receive_time_valid,
    .static_yaw_hold=nav.static_yaw_hold,.raw_compass_rate_dps=observed_raw_compass_rate_dps,
    .corrected_rate_dps=observed_corrected_rate_dps,.propagation_step_deg=heading_propagation_step_deg,
    .raw_turn_total_deg=timing_gyro_deg,.corrected_turn_total_deg=corrected_turn_total_deg,
    .observer_scale=gyro_calibration.scale,.observer_bias_dps=gyro_calibration.bias_dps,
    .observer_candidate_scale=gyro_calibration.candidate_scale,
    .observer_candidate_bias_dps=gyro_calibration.candidate_bias_dps,
    .observer_residual_rms_dps=gyro_calibration.residual_rms_dps,
    .observer_count=gyro_calibration.count,.observer_stable_intervals=gyro_calibration.stable_intervals,
    .observer_updates=gyro_calibration.updates,.observer_rejected=gyro_calibration.rejected,
    .observer_calibrated=gyro_calibration.calibrated};
  for(unsigned axis=0;axis<3U;++axis){s->gyro_rps[axis]=i->gyro_rps[axis];s->euler_rad[axis]=i->euler_rad[axis];}
}

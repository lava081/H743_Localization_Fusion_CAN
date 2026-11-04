/* USART1 canonical contract: main repository protocol/h743/v3/h743.proto.
 * Generated typed payload/codec: App/protocol/wire_schema_generated.h, wire_pb_codec.c. */
#include "telemetry_v3.h"
#include <math.h>
#include <string.h>
void telemetry_v3_clock_capture(telemetry_v3_clock_snapshot_t *snapshot,const mcu_time_ref_t *s,uint64_t tick)
{
  telemetry_v3_clock_ref(&snapshot->reference,s);
  snapshot->evaluation_tick_us=tick;snapshot->captured=1;
}
size_t telemetry_v3_clock_prefix(const telemetry_v3_clock_snapshot_t *snapshot,const mcu_time_ref_t *live,fusion_timing_snapshot_t *t,
  const wire_v3_header_t *header,uint8_t *out,size_t capacity)
{
  const wire_payload_clock_ref_t *r=&snapshot->reference;
  size_t n=0;
  if(snapshot->captured && header && header->kind==WIRE_KIND_CLOCK_REF &&
     live && r->counter_epoch==live->counter_epoch && r->reference_epoch==live->reference_epoch &&
     r->mapping_epoch==live->mapping_epoch && r->source_epoch==live->source_epoch &&
     (!r->tai_valid || live->tai_valid) && (!r->utc_valid || live->utc_valid) &&
     snapshot->evaluation_tick_us==t->evaluation_tick_us &&
     r->counter_epoch==t->counter_epoch && r->reference_epoch==t->reference_epoch &&
     r->mapping_epoch==t->mapping_epoch && r->map_sequence==t->map_sequence) {
    uint8_t payload[WIRE_PAYLOAD_CLOCK_REF_BYTES];
    n=wire_schema_encode_clock_ref(payload,sizeof(payload),r);
    if(n)n=wire_v3_encode(out,capacity,header,payload,n);
  }
  if(!n){t->tai_valid=0;t->utc_valid=0;t->tai_ns=0;}
  return n;
}
void telemetry_v3_clock_ref(wire_payload_clock_ref_t *v,const mcu_time_ref_t *s)
{
  int64_t rate=s->period_us?((INT64_C(1000000)-(int64_t)s->period_us)*1000000000)/(int64_t)s->period_us:0;
  /* Integer lock supplies an estimate, not a physical total-error witness.
   * This producer has no audited total-bound input, so neither PPS/qErr nor
   * nominal configuration may promote it to TOTAL_BOUND. Bound flags retain
   * their existing independent meaning and are copied without fabrication. */
  uint8_t qualification=s->tai_valid && s->integer_contract_verified?
    WIRE_ENUM_TIME_QUALITY_ESTIMATE:WIRE_ENUM_TIME_QUALITY_UNKNOWN;
  *v=(wire_payload_clock_ref_t){.counter_epoch=s->counter_epoch,.reference_id=10,
    .reference_epoch=s->reference_epoch,.mapping_epoch=s->mapping_epoch,.map_sequence=s->map_sequence,
    .anchor_tick_us=s->anchor_tick_us,.anchor_tai_ns=s->anchor_tai_ns,.tick_hz=1000000,
    .rate_correction_ppb=rate,.rate_bound_known=s->rate_bound_known,.rate_error_ppb=s->rate_error_ppb,
    .valid_from_tick_us=s->anchor_tick_us>500000?s->anchor_tick_us-500000:0,
    .valid_until_tick_us=s->support_expires_tick_us<s->anchor_tick_us+1500000?
      s->support_expires_tick_us:s->anchor_tick_us+1500000,.tai_valid=s->tai_valid,
    .utc_valid=s->tai_valid && s->utc_valid,.tai_minus_utc_s=s->tai_minus_utc_s,.leap_state=s->leap_state,
    .uncertainty_known=s->uncertainty_known,.uncertainty_ns=s->uncertainty_ns,
    .qualification=qualification,.state=s->state,.reason_flags=s->reason_flags,
    .pps_sequence=s->pps_sequence,.association_streak=s->streak,.source_epoch=s->source_epoch,
    .timegps_sequence=s->timegps_sequence,.timtp_sequence=s->timtp_sequence,.raw_qerr_ps=s->raw_qerr_ps,
    .qerr_valid=s->qerr_valid,.integer_second_qualified=s->integer_contract_verified};
}
void telemetry_v3_localization(wire_payload_localization_t *v,const FusionPose_t *p,float dual,uint8_t dual_valid,float fused)
{
  *v=(wire_payload_localization_t){0};
  uint8_t geo=p->absolute_position_valid || (p->estimate_flags&FUSION_ESTIMATE_GEODETIC);
  uint8_t local=p->position_valid || (p->estimate_flags&FUSION_ESTIMATE_LOCAL);
  uint8_t heading=p->heading_valid || (p->estimate_flags&FUSION_ESTIMATE_HEADING);
  uint8_t speed=p->speed_valid || (p->estimate_flags&FUSION_ESTIMATE_SPEED);
  float degrees=fmodf(p->yaw*(180.0F/3.14159265358979323846F),360.0F);
  if(degrees<0.0F)degrees+=360.0F;
  v->ts=p->timestamp_ms;v->lat=geo?p->latitude:NAN;v->lon=geo?p->longitude:NAN;
  v->alt=geo?p->altitude:NAN;v->accuracy=geo?p->position_accuracy:NAN;
  v->x=local?p->local_east_m:NAN;v->y=local?p->local_north_m:NAN;
  v->heading=heading?degrees:NAN;v->speed=speed?p->vehicle_speed_mps:NAN;
  v->mode=(uint8_t)p->mode;v->valid=p->position_valid;
  v->dual_heading=dual;v->dual_valid=dual_valid;
  v->fused_heading=(p->fused_heading_valid || (p->estimate_flags&FUSION_ESTIMATE_HEADING))?fused:NAN;
  v->coord=WIRE_ENUM_COORD_ENU;v->position_valid=p->position_valid;
  v->speed_valid=p->speed_valid;v->wheel_valid=p->wheel_valid;
  v->wheel_source=p->wheel_source;v->heading_valid=p->heading_valid;
  v->fused_heading_valid=p->fused_heading_valid;
  v->absolute_position_valid=p->absolute_position_valid;v->rtk_status=p->fix_type;
}
uint8_t telemetry_v3_heading_source(const char *s)
{
  static const char *const names[]={"NONE","UNALIGNED","IMU_ALIGNED","DUAL_GNSS","DUAL_REALIGNED","DUAL_RECOVERING","COURSE_INIT","IMU_INITIAL","IMU_PROVISIONAL","IMU_MANUAL_COARSE"};
  if(s)for(unsigned i=0;i<sizeof(names)/sizeof(names[0]);++i)if(!strcmp(s,names[i]))return (uint8_t)i;
  return UINT8_MAX; /* Unknown source rejects the whole typed frame. */
}
void telemetry_v3_navigation(wire_payload_nav_diag_t *v,uint32_t now,const fusion_nav_diag_t *d,const fusion_frame_t *f,const WheelSpeedData *w,const FusionPose_t *p,const yb_mra02_stats_t *imu,uint32_t mask)
{
  *v=(wire_payload_nav_diag_t){.ts=now,.source=d->position_source,.dr=d->dr_active,
    .continuous=d->continuous,.aligned=d->heading_aligned,.alignment_source=d->heading_alignment_source,
    .estimate_flags=p->estimate_flags,.heading_reliable=d->heading_reference_valid,.accuracy_current=0,
    .stationary=d->stationary,.static_hold=d->static_hold,.static_degraded=d->static_degraded,
    .drift_reject=d->drift_reject_count,.origin_valid=d->origin_valid,
    .origin_lat=d->origin_latitude_deg,.origin_lon=d->origin_longitude_deg,
    .dr_age=d->dr_age_ms,.aiding_age=d->aiding_age_ms,.dr_distance=d->dr_distance_m,
    .limit=d->limit_exceeded,.recovery=d->recovery_count,.gnss_reject=d->rejected_gnss,
    .heading_reject=d->rejected_heading,.time_gap=d->time_gaps,.reanchors=d->reanchors,.debug_mask=mask,
    .imu_age=f->imu.euler_valid?now-f->imu.euler_timestamp_ms:UINT32_MAX,
    .gnss_a_age=f->gnss_a.state==SENSOR_ONLINE?now-f->gnss_a.timestamp_ms:UINT32_MAX,
    .gnss_b_age=f->gnss_b.state==SENSOR_ONLINE?now-f->gnss_b.timestamp_ms:UINT32_MAX,
    .wheel_age=w->valid?now-w->timestamp_ms:UINT32_MAX,.gnss_hacc_limit=FUSION_GNSS_MAX_HACC_M,.fusion_policy=1,
    .aid_level=d->aiding_level,.aid_target=d->aiding_target,.aid_interval=d->aiding_interval_ms,
    .corrections=d->position_corrections,.imu_reject=d->imu_yaw_rejects,.static_yaw_hold=d->static_yaw_hold,
    .wheel_slip=w->slip_suspected,.wheel_dir_fault=w->direction_mismatch,
    .imu_raw_age=f->imu.raw_valid?now-f->imu.raw_timestamp_ms:UINT32_MAX,
    .imu_crc=imu->checksum_error_count,.imu_timeout=imu->timeout_count,
    .heading_aid_age=d->heading_aid_age_ms,.heading_recovery=d->heading_recovery,
    .dual_acc=d->dual_heading_accuracy_deg,.imu_yaw_bias=d->imu_yaw_bias_deg,.manual_yaw_err=d->manual_heading_error_deg};
}
void telemetry_v3_time(wire_payload_time_diag_t *v,const pps_time_snapshot_t *p)
{
  const pps_time_state_t *s=&p->state;
  *v=(wire_payload_time_diag_t){.ts=p->ts,.pps_count=s->count,.pps_tick_ms=s->tick_ms,
    .pps_age_ms=p->age_ms,.period_ms=s->period_ms,.period_valid=p->period_valid,
    .capture_mode=WIRE_ENUM_CAPTURE_MODE_TIM2_CH1,.source=WIRE_ENUM_PPS_SOURCE_GPS_PPS,
    .utc_valid=0,.protocol=1,.pps_capture_us=s->capture_us,.timer_hz=1000000,
    .timer_now_us=p->timer_now_us,.period_us=s->period_us,.pps_seen=s->seen,
    .pps_fresh=s->timer_ready && s->fresh,.overcapture=s->overcapture,
    .period_reject=s->period_reject,.timer_ready=s->timer_ready,
    .init_count=s->init_count,.pps_irq_delay_us=s->irq_delay_us};
}

/* Preserve the raw sample even when stationary policy applies zero propagation.
 * Age validity is separate from retained numeric values and sample freshness. */
static uint32_t heading_age(uint64_t report,uint64_t event,uint8_t valid)
{ return valid && report>=event && report-event<UINT32_MAX?(uint32_t)(report-event):UINT32_MAX; }
void telemetry_v3_heading_diag(wire_payload_heading_diag_t *v,const fusion_heading_observation_t *s,
  uint64_t report,uint32_t counter_epoch)
{
  uint8_t same=s->counter_epoch==counter_epoch;
  uint32_t evaluation_age=heading_age(report,s->evaluation_tick_us,same && s->evaluation_time_valid);
  uint32_t raw_age=heading_age(report,s->raw_receive_tick_us,same && s->raw_receive_time_valid);
  uint32_t euler_age=heading_age(report,s->euler_receive_tick_us,same && s->euler_receive_time_valid);
  uint16_t flags=(evaluation_age!=UINT32_MAX?1U:0U)|(s->raw_valid?2U:0U)|(s->euler_valid?4U:0U)|
    (raw_age!=UINT32_MAX?8U:0U)|(euler_age!=UINT32_MAX?16U:0U)|(s->static_yaw_hold?32U:0U)|
    (s->observer_calibrated?64U:0U);
  *v=(wire_payload_heading_diag_t){.ts=s->timestamp_ms,.raw_ts=s->raw_timestamp_ms,.euler_ts=s->euler_timestamp_ms,
    .counter_epoch=s->counter_epoch,.pose_sequence=s->pose_sequence,.evaluation_age_us=evaluation_age,
    .imu_source_epoch=s->source_epoch,.raw_sequence=s->raw_sequence,.euler_sequence=s->euler_sequence,
    .raw_receive_age_us=raw_age,.euler_receive_age_us=euler_age,.flags=flags,
    .gyro_x_rps=s->raw_sequence?s->gyro_rps[0]:NAN,.gyro_y_rps=s->raw_sequence?s->gyro_rps[1]:NAN,
    .gyro_z_rps=s->raw_sequence?s->gyro_rps[2]:NAN,.roll_rad=s->euler_sequence?s->euler_rad[0]:NAN,
    .pitch_rad=s->euler_sequence?s->euler_rad[1]:NAN,.raw_yaw_rate_dps=s->raw_compass_rate_dps,
    .applied_yaw_rate_dps=s->corrected_rate_dps,.turn_step_deg=s->propagation_step_deg,
    .raw_turn_deg=s->raw_turn_total_deg,.applied_turn_deg=s->corrected_turn_total_deg,
    .cal_scale=s->observer_scale,.cal_bias_dps=s->observer_bias_dps,.cal_updates=s->observer_updates,
    .cal_rejected=s->observer_rejected,.cal_window_count=s->observer_count,.cal_stable_intervals=s->observer_stable_intervals};
}

/* Bounded latest snapshot; raw identity never advances on report/timeout. */
void telemetry_v3_gnss_pvt(wire_payload_gnss_pvt_t *v,const gnss_sample_t *s,
  const zed_f9p_stats_t *d,uint16_t source,uint32_t counter,uint32_t now)
{
  uint8_t seen=s->source_sequence!=0;
  uint32_t age=seen?(uint32_t)(now-s->timestamp_ms):UINT32_MAX;
  uint8_t valid=seen && d->pvt_valid && s->state==SENSOR_ONLINE && age<=ZED_F9P_DATA_MAX_AGE_MS;
  *v=(wire_payload_gnss_pvt_t){.source_id=source,.counter_epoch=counter,
    .source_epoch=s->source_epoch,.source_sequence=s->source_sequence,.itow_ms=seen?s->itow_ms:0,
    .received_tick_us=s->receive_tick_us,.receive_age_ms=age,
    .latitude_deg=seen?s->latitude_deg:NAN,.longitude_deg=seen?s->longitude_deg:NAN,
    .ellipsoid_height_m=seen?s->ellipsoid_height_m:NAN,
    .velocity_east_mps=seen?s->velocity_east_mps:NAN,.velocity_north_mps=seen?s->velocity_north_mps:NAN,
    .velocity_up_mps=seen?-s->velocity_down_mps:NAN,
    .horizontal_accuracy_m=seen?s->horizontal_accuracy_m:NAN,
    .vertical_accuracy_m=seen?s->vertical_accuracy_m:NAN,
    .speed_accuracy_mps=seen?s->velocity_accuracy_mps:NAN,
    .fix_type=d->fix_type,.rtk_status=d->rtk_state,.num_sv=d->num_sv,
    .fix_ok=d->gnss_fix_ok,.differential=d->diff_soln,.position_valid=valid,
    .velocity_valid=valid && s->velocity_vector_valid,
    .receive_time_valid=seen && s->receive_time_valid};
}

uint32_t telemetry_v3_collector_capabilities(uint8_t rx_dma_available)
{
  return 2U | (rx_dma_available?1U:0U);
}

void telemetry_v3_raw_imu(wire_payload_raw_imu_t *v,const imu_sample_t *s,uint32_t counter,uint32_t now)
{
  uint8_t seen=s->raw_sequence!=0;
  uint32_t age=seen?(uint32_t)(now-s->raw_timestamp_ms):UINT32_MAX;
  uint8_t valid=seen && s->raw_valid && s->state==SENSOR_ONLINE && age<=100U;
  *v=(wire_payload_raw_imu_t){.source_id=20,.counter_epoch=counter,.source_epoch=s->source_epoch,
    .source_sequence=s->raw_sequence,.received_tick_us=s->raw_receive_tick_us,.receive_age_ms=age,
    .accel_x_mps2=seen?s->accel_mps2[0]:NAN,.accel_y_mps2=seen?s->accel_mps2[1]:NAN,
    .accel_z_mps2=seen?s->accel_mps2[2]:NAN,.gyro_x_rps=seen?s->gyro_rps[0]:NAN,
    .gyro_y_rps=seen?s->gyro_rps[1]:NAN,.gyro_z_rps=seen?s->gyro_rps[2]:NAN,
    .raw_valid=valid,.receive_time_valid=seen && s->raw_receive_time_valid};
}

void telemetry_v3_raw_wheel(wire_payload_raw_wheel_t *v,const PhysicalWheelSpeed *s,uint32_t counter,uint32_t now)
{
  uint8_t seen=s->timing.source_sequence!=0;
  uint32_t age=seen?(uint32_t)(now-s->timestamp_ms):UINT32_MAX;
  uint8_t live=seen && age<=PHYSICAL_WHEEL_DMA_TIMEOUT_MS;
  uint8_t left=live && s->wheel_valid_fl && s->age_ms_fl<PHYSICAL_WHEEL_TIMEOUT_MS &&
    age<PHYSICAL_WHEEL_TIMEOUT_MS-s->age_ms_fl;
  uint8_t right=live && s->wheel_valid_fr && s->age_ms_fr<PHYSICAL_WHEEL_TIMEOUT_MS &&
    age<PHYSICAL_WHEEL_TIMEOUT_MS-s->age_ms_fr;
  *v=(wire_payload_raw_wheel_t){.source_id=30,.counter_epoch=counter,.source_epoch=s->timing.source_epoch,
    .source_sequence=s->timing.source_sequence,.received_tick_us=s->timing.receive_tick_us,.receive_age_ms=age,
    .interval_start_tick_us=s->timing.interval_start_tick_us,.interval_end_tick_us=s->timing.interval_end_tick_us,
    .left_mps=seen?s->wheel_fl_mps:NAN,.right_mps=seen?s->wheel_fr_mps:NAN,
    .left_pulse_count=s->pulse_count_fl,.right_pulse_count=s->pulse_count_fr,
    .left_age_ms=s->age_ms_fl,.right_age_ms=s->age_ms_fr,.left_valid=left,.right_valid=right,
    .direction_mismatch=left && right && s->direction_mismatch,
    .event_time_valid=live && (left || right) && s->timing.event_time_valid,
    .receive_time_valid=seen && s->receive_time_valid};
}

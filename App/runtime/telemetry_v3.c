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

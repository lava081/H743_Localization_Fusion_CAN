#include "navigation_text.h"
#include "localization_text.h"
#include <stdio.h>
int navigation_text_format(char *line,size_t capacity,uint32_t now,
    const fusion_nav_diag_t *d,const fusion_frame_t *f,const WheelSpeedData *w,
    const FusionPose_t *snapshot,const yb_mra02_stats_t *imu_stats,uint32_t debug_mask)
{
  char lat[24],lon[24],dist[24];
  if (!line || !capacity || !d || !f || !w || !snapshot || !imu_stats) return 0;
  localization_fmt_fixed(lat,sizeof(lat),d->origin_latitude_deg,8);
  localization_fmt_fixed(lon,sizeof(lon),d->origin_longitude_deg,8);
  localization_fmt_fixed(dist,sizeof(dist),d->dr_distance_m,3);
  int n=snprintf(line,capacity,
      "NAV_DIAG,ts=%lu,source=%u,dr=%u,continuous=%u,aligned=%u,alignment_source=%u,estimate_flags=%u,heading_reliable=%u,accuracy_current=%u,stationary=%u,static_hold=%u,static_degraded=%u,drift_reject=%u,origin_valid=%u,origin_lat=%s,origin_lon=%s,dr_age=%lu,aiding_age=%lu,dr_distance=%s,limit=%u,recovery=%u,gnss_reject=%lu,heading_reject=%lu,time_gap=%lu,reanchors=%lu,debug_mask=%lu,imu_age=%lu,gnss_a_age=%lu,gnss_b_age=%lu,wheel_age=%lu,gnss_hacc_limit=%.3f,fusion_policy=1,aid_level=%u,aid_target=%u,aid_interval=%lu,corrections=%lu,imu_reject=%lu,static_yaw_hold=%u,wheel_slip=%u,wheel_dir_fault=%u,imu_raw_age=%lu,imu_crc=%lu,imu_timeout=%lu,heading_aid_age=%lu,heading_recovery=%u,dual_acc=%.3f,imu_yaw_bias=%.3f,manual_yaw_err=%.3f\r\n",
      (unsigned long)now,(unsigned)d->position_source,(unsigned)d->dr_active,
      (unsigned)d->continuous,(unsigned)d->heading_aligned,(unsigned)d->heading_alignment_source,(unsigned)snapshot->estimate_flags,(unsigned)d->heading_reference_valid,0U,(unsigned)d->stationary,(unsigned)d->static_hold,(unsigned)d->static_degraded,(unsigned)d->drift_reject_count,(unsigned)d->origin_valid,
      lat,lon,(unsigned long)d->dr_age_ms,(unsigned long)d->aiding_age_ms,dist,(unsigned)d->limit_exceeded,
      (unsigned)d->recovery_count,(unsigned long)d->rejected_gnss,
      (unsigned long)d->rejected_heading,(unsigned long)d->time_gaps,
      (unsigned long)d->reanchors,(unsigned long)debug_mask,
      (unsigned long)(f->imu.euler_valid?now-f->imu.euler_timestamp_ms:UINT32_MAX),
      (unsigned long)(f->gnss_a.state==SENSOR_ONLINE?now-f->gnss_a.timestamp_ms:UINT32_MAX),
      (unsigned long)(f->gnss_b.state==SENSOR_ONLINE?now-f->gnss_b.timestamp_ms:UINT32_MAX),
      (unsigned long)(w->valid?now-w->timestamp_ms:UINT32_MAX),
      (double)FUSION_GNSS_MAX_HACC_M,
      (unsigned)d->aiding_level,(unsigned)d->aiding_target,(unsigned long)d->aiding_interval_ms,
      (unsigned long)d->position_corrections,(unsigned long)d->imu_yaw_rejects,
      (unsigned)d->static_yaw_hold,(unsigned)w->slip_suspected,(unsigned)w->direction_mismatch,
      (unsigned long)(f->imu.raw_valid?now-f->imu.raw_timestamp_ms:UINT32_MAX),
      (unsigned long)imu_stats->checksum_error_count,(unsigned long)imu_stats->timeout_count,
      (unsigned long)d->heading_aid_age_ms,(unsigned)d->heading_recovery,
      (double)d->dual_heading_accuracy_deg,(double)d->imu_yaw_bias_deg,(double)d->manual_heading_error_deg);
  if(n<=0 || (size_t)n>=capacity) {line[0]=0;return 0;}
  return n;
}
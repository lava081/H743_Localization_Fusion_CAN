#ifndef FUSION_TIMING_H
#define FUSION_TIMING_H
#include <stdint.h>
#define FUSION_HISTORY_CAPACITY 64U
typedef struct {
  uint16_t source_id;
  uint32_t source_epoch;
  uint64_t source_sequence,event_tick_us,receive_tick_us,interval_start_tick_us,interval_end_tick_us;
  uint8_t event,event_time_valid,physical_event_verified,uncertainty_known;
  uint64_t uncertainty_ns;
} fusion_input_time_t;
typedef struct {
  uint64_t pose_sequence,evaluation_tick_us,map_sequence;
  uint32_t counter_epoch,reference_epoch,mapping_epoch,origin_epoch;
  int64_t tai_ns;
  uint64_t input_uncertainty_ns;
  double origin_lat,origin_lon;
  uint8_t evaluation_time_valid,tai_valid,utc_valid,input_time_qualified,input_uncertainty_known;
  uint8_t origin_valid,continuous,heading_reliable;
  fusion_input_time_t imu_raw,imu_euler,wheel,gnss_aid;
} fusion_timing_snapshot_t;
typedef struct {uint64_t tick_us;double east_m,north_m,gyro_deg;} fusion_history_record_t;
typedef struct {
  fusion_history_record_t records[FUSION_HISTORY_CAPACITY];
  uint8_t head,count;
  uint32_t epoch;
} fusion_history_t;
void fusion_history_init(fusion_history_t *);
void fusion_history_push(fusion_history_t *,uint64_t,double,double,double,uint32_t,uint8_t);
int fusion_history_delta(const fusion_history_t *,uint64_t,double *,double *,double *);
typedef void (*fusion_evaluation_clock_fn_t)(fusion_timing_snapshot_t *);
typedef int (*fusion_gnss_measurement_fn_t)(unsigned source,uint32_t tow_ms,uint64_t now_us,uint64_t *measurement_us);
#endif

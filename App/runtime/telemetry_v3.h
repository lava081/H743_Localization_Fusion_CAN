#ifndef TELEMETRY_V3_H
#define TELEMETRY_V3_H
#include "wire_schema_generated.h"
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "pps_time.h"
#include "yb_mra02.h"
#include "mcu_time_ref.h"
void telemetry_v3_localization(wire_payload_localization_t *,const FusionPose_t *,float,uint8_t,float);
void telemetry_v3_navigation(wire_payload_nav_diag_t *,uint32_t,const fusion_nav_diag_t *,const fusion_frame_t *,const WheelSpeedData *,const FusionPose_t *,const yb_mra02_stats_t *,uint32_t);
void telemetry_v3_time(wire_payload_time_diag_t *,const pps_time_snapshot_t *);
void telemetry_v3_clock_ref(wire_payload_clock_ref_t *,const mcu_time_ref_t *);
uint8_t telemetry_v3_heading_source(const char *);
#endif

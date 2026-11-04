#ifndef TELEMETRY_V3_H
#define TELEMETRY_V3_H
/* Public UART contract (workspace root):
 * yinxicar-tree-support-main/protocol/h743/v3/h743.proto.
 * The CLOCK_REF prefix is a complete standard Protobuf/COBS frame; LOC
 * remains a separate unchanged frame immediately following its delimiter. */
#include "wire_schema_generated.h"
#include "fusion_pipeline.h"
#include "fusion_output.h"
#include "pps_time.h"
#include "yb_mra02.h"
#include "mcu_time_ref.h"
#include "zed_f9p.h"
#include "physical_wheel_speed.h"
/* HELLO bit0 retains RX-DMA availability; bit1 identifies collector firmware. */
uint32_t telemetry_v3_collector_capabilities(uint8_t rx_dma_available);
void telemetry_v3_raw_imu(wire_payload_raw_imu_t *,const imu_sample_t *,uint32_t,uint32_t);
void telemetry_v3_raw_wheel(wire_payload_raw_wheel_t *,const PhysicalWheelSpeed *,uint32_t,uint32_t);
void telemetry_v3_gnss_pvt(wire_payload_gnss_pvt_t *,const gnss_sample_t *,const zed_f9p_stats_t *,uint16_t,uint32_t,uint32_t);
void telemetry_v3_localization(wire_payload_localization_t *,const FusionPose_t *,float,uint8_t,float);
void telemetry_v3_navigation(wire_payload_nav_diag_t *,uint32_t,const fusion_nav_diag_t *,const fusion_frame_t *,const WheelSpeedData *,const FusionPose_t *,const yb_mra02_stats_t *,uint32_t);
/*1Hz captured evaluation diagnostic; report TIM2 tick is its envelope clock. */
void telemetry_v3_heading_diag(wire_payload_heading_diag_t *,const fusion_heading_observation_t *,uint64_t,uint32_t);
void telemetry_v3_time(wire_payload_time_diag_t *,const pps_time_snapshot_t *);
void telemetry_v3_clock_ref(wire_payload_clock_ref_t *,const mcu_time_ref_t *);
/* One latest evaluation snapshot, not map history. Payload is frozen at the
 * same evaluation as the pose; envelope clock is sampled at report time. */
typedef struct {
  wire_payload_clock_ref_t reference;
  uint64_t evaluation_tick_us;
  uint8_t captured;
} telemetry_v3_clock_snapshot_t;
void telemetry_v3_clock_capture(telemetry_v3_clock_snapshot_t *,const mcu_time_ref_t *,uint64_t);
/* Returns a complete delimited CLOCK_REF frame. A mismatch or encoding
 * failure clears absolute sidecar qualification, never suppressing LOC. */
size_t telemetry_v3_clock_prefix(const telemetry_v3_clock_snapshot_t *,const mcu_time_ref_t *,fusion_timing_snapshot_t *,
  const wire_v3_header_t *,uint8_t *,size_t);
uint8_t telemetry_v3_heading_source(const char *);
#endif

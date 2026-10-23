/* USART1 canonical contract: main repository protocol/h743/v3/h743.proto.
 * Generated typed payload/codec: App/protocol/wire_schema_generated.h, wire_pb_codec.c. */
#include "navigation_protocol.h"
#include <stdio.h>
#include <stddef.h>
static uint32_t nav_seq;
void navigation_emit(uint32_t t,const imu_sample_t*i,const zed_f9p_stats_t*a,const zed_f9p_stats_t*b,navigation_tx_fn tx){char x[240];int n;
n=snprintf(x,sizeof(x),"IMU seq=%lu t_ms=%lu valid=%u status=%u ax=%ld ay=%ld az=%ld gx=%ld gy=%ld gz=%ld\r\n",(unsigned long)nav_seq++,(unsigned long)t,(unsigned)(i->state==SENSOR_ONLINE),(unsigned)i->state,(long)(i->accel_mps2[0]*1000000.0F),(long)(i->accel_mps2[1]*1000000.0F),(long)(i->accel_mps2[2]*1000000.0F),(long)(i->gyro_rps[0]*1000000.0F),(long)(i->gyro_rps[1]*1000000.0F),(long)(i->gyro_rps[2]*1000000.0F));if(n>0&&(size_t)n<sizeof(x))tx(x,(uint16_t)n);
n=snprintf(x,sizeof(x),"GNSS_RTK seq=%lu t_ms=%lu valid=%u status=%u A_lat=%ld A_lon=%ld A_alt=0 A_fix=%u A_rtk=%u B_lat=%ld B_lon=%ld B_alt=0 B_fix=%u B_rtk=%u heading=0 heading_accuracy=0 baseline=0 baseline_valid=0\r\n",(unsigned long)nav_seq++,(unsigned long)t,(unsigned)(a->pvt_valid||b->pvt_valid),(unsigned)((a->online?1U:0U)|((b->online?1U:0U)<<1)),(long)a->lat_e7,(long)a->lon_e7,(unsigned)a->fix_type,(unsigned)a->rtk_state,(long)b->lat_e7,(long)b->lon_e7,(unsigned)b->fix_type,(unsigned)b->rtk_state);if(n>0&&(size_t)n<sizeof(x))tx(x,(uint16_t)n);
n=snprintf(x,sizeof(x),"WHEEL seq=%lu t_ms=%lu valid=0 status=UNCALIBRATED left_pulse=%lu right_pulse=%lu left_speed=0 right_speed=0 left_pulse_rate=%lu right_pulse_rate=%lu wheel_valid=0\r\n",(unsigned long)nav_seq++,(unsigned long)t,(unsigned long)wheel_left_pulses(),(unsigned long)wheel_right_pulses(),(unsigned long)wheel_left_rate(),(unsigned long)wheel_right_rate());if(n>0&&(size_t)n<sizeof(x))tx(x,(uint16_t)n);
n=snprintf(x,sizeof(x),"SYSTEM_STATUS seq=%lu t_ms=%lu valid=1 status=OK imu_status=%u gnss_a_status=%u gnss_b_status=%u wheel_status=NOT_CONNECTED\r\n",(unsigned long)nav_seq++,(unsigned long)t,(unsigned)i->state,(unsigned)a->rtk_state,(unsigned)b->rtk_state);if(n>0&&(size_t)n<sizeof(x))tx(x,(uint16_t)n);}

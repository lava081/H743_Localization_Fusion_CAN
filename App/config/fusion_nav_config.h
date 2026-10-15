#ifndef FUSION_NAV_CONFIG_H
#define FUSION_NAV_CONFIG_H
/* Bench calibration is required to establish actual mounting direction.
 * +1 preserves the existing installation convention; -1 supports mathematical
 * CCW IMU yaw. Only yaw increments are used after dual-antenna alignment. */
#ifndef FUSION_IMU_YAW_TO_COMPASS_SIGN
#define FUSION_IMU_YAW_TO_COMPASS_SIGN 1
#endif
#if FUSION_IMU_YAW_TO_COMPASS_SIGN != 1 && FUSION_IMU_YAW_TO_COMPASS_SIGN != -1
#error "FUSION_IMU_YAW_TO_COMPASS_SIGN must be +1 or -1"
#endif
/* Operational validity budgets; neither value is a measured accuracy bound. */
#ifndef FUSION_DR_MAX_AGE_MS
#define FUSION_DR_MAX_AGE_MS 30000U
#endif
#ifndef FUSION_DR_MAX_DISTANCE_M
#define FUSION_DR_MAX_DISTANCE_M 300.0F
#endif
#define FUSION_IMU_MAX_AGE_MS 100U
#define FUSION_GNSS_MAX_AGE_MS 1500U
#define FUSION_WHEEL_MAX_AGE_MS 500U
#define FUSION_INTEGRATION_MAX_GAP_MS 50U
#define FUSION_GNSS_RECOVERY_FIXES 3U
#define FUSION_GNSS_REANCHOR_FIXES 5U
#define FUSION_GNSS_RECOVERY_MAX_GAP_MS 1500U
#define FUSION_GNSS_RECOVERY_MARGIN_M 5.0F
#define FUSION_GNSS_MAX_HACC_M 20.0F
#define FUSION_GNSS_INNOVATION_MIN_M 5.0F
#define FUSION_GNSS_INNOVATION_MAX_M 100.0F
#define FUSION_HEADING_INNOVATION_MAX_DEG 45.0F
#define FUSION_HEADING_CORRECTION_MAX_DEG 5.0F
#define FUSION_MAX_WHEEL_SPEED_MPS 100.0F
/* Course bootstrap assumes ordinary straight rolling (no lateral slip).
 * It estimates body heading from signed wheel direction, not course at rest. */
#define FUSION_COURSE_MIN_SPEED_MPS 3.0F
#define FUSION_COURSE_MAX_SACC_MPS 0.3F
#define FUSION_COURSE_MAX_GYRO_RPS 0.15F
#define FUSION_COURSE_MAX_ERROR_DEG 10.0F
#define FUSION_COURSE_ALIGN_FIXES 3U
/* Static integrity guards are behavior thresholds, not accuracy claims. */
#define FUSION_STATIC_ENTER_MS 2000U
#define FUSION_STATIC_EXIT_MS 100U
#define FUSION_STATIC_ENTER_SPEED_MPS 0.025F
#define FUSION_STATIC_EXIT_SPEED_MPS 0.080F
#define FUSION_STATIC_ENTER_GYRO_RPS 0.025F
#define FUSION_STATIC_EXIT_GYRO_RPS 0.080F
#define FUSION_STATIC_GNSS_DRIFT_M 0.50F
#define FUSION_STATIC_HARD_JUMP_M 3.0F
#define FUSION_DRIFT_MIN_GATE_M 0.50F
#define FUSION_DRIFT_HACC_SCALE 3.0F
#define FUSION_DRIFT_DISTANCE_SCALE 0.01F
#define FUSION_DRIFT_REJECT_COUNT 3U
#define FUSION_DRIFT_WINDOW_MS 1000U
#endif

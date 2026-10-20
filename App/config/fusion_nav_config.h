#ifndef FUSION_NAV_CONFIG_H
#define FUSION_NAV_CONFIG_H
/* Euler yaw seeds the temporary mounting reference only. Magnetic Euler yaw
 * is not used for turn propagation. Keep its mounting calibration independent
 * of the raw angular-rate sign, verified against fresh dual turns on sd9. */
#ifndef FUSION_IMU_YAW_TO_COMPASS_SIGN
#define FUSION_IMU_YAW_TO_COMPASS_SIGN 1
#endif
#ifndef FUSION_GYRO_YAW_TO_COMPASS_SIGN
#define FUSION_GYRO_YAW_TO_COMPASS_SIGN -1
#endif
#if FUSION_GYRO_YAW_TO_COMPASS_SIGN != 1 && FUSION_GYRO_YAW_TO_COMPASS_SIGN != -1
#error "FUSION_GYRO_YAW_TO_COMPASS_SIGN must be +1 or -1"
#endif
/* Temporary sd9 initial reference, explicitly revised by user on 2026-10-20.
 * Equal-weight means of today's >=20s continuous dual/gyro windows:
 * (125.36262482 + 124.08167764)/2 = 124.72215123 deg. This remains coarse;
 * one window is mostly stationary, and a capture-start fit is not a verified
 * repeatable boot mounting calibration. See docs/ARROW_ALIGNMENT_20261020.md.
 * Runtime dual heading supersedes this seed; never force boot north or write
 * runtime calibration to Flash. Recheck after IMU reference/power reset. */
#ifndef FUSION_MANUAL_HEADING_ENABLE
#define FUSION_MANUAL_HEADING_ENABLE 1
#endif
#ifndef FUSION_MANUAL_HEADING_OFFSET_DEG
#define FUSION_MANUAL_HEADING_OFFSET_DEG 124.722F
#endif
#define FUSION_MANUAL_HEADING_REFERENCE_ERROR_DEG 5.0F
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
#define FUSION_AID_STRONG_HACC_M 0.5F
#define FUSION_AID_NORMAL_HACC_M 3.0F
#define FUSION_AID_UPGRADE_FIXES 3U
#define FUSION_AID_UPGRADE_DWELL_MS 2000U
/* A weak reference can recover at rest AND in motion after its DR budget
 * expires. Confirm a strictly better differential solution against intervening
 * wheel/IMU motion, then use bounded aiding; never jump or reset ENU. */
/* Same-tier Float improvements need >=4x reported hAcc improvement, <=0.1m
 * and no carrier downgrade. This remains an integrity policy, not ground truth. */
#define FUSION_REFERENCE_PRECISE_HACC_M 0.1F
#define FUSION_REFERENCE_HACC_RATIO 4.0F
#define FUSION_REFERENCE_UPGRADE_FIXES 5U
#define FUSION_REFERENCE_UPGRADE_DWELL_MS 4000U
#define FUSION_REFERENCE_UPGRADE_SPREAD_M 0.5F
/* A sudden sensor yaw reset is not vehicle motion. Mounting remains explicit. */
#define FUSION_IMU_YAW_JUMP_MARGIN_DEG 5.0F
#define FUSION_IMU_MAX_YAW_RATE_DPS 500.0F
#define FUSION_GNSS_INNOVATION_MIN_M 5.0F
#define FUSION_GNSS_INNOVATION_MAX_M 100.0F
#define FUSION_HEADING_INNOVATION_MAX_DEG 45.0F
#define FUSION_HEADING_CORRECTION_MAX_DEG 5.0F
#define FUSION_HEADING_RECOVERY_RATE_DPS 5.0F
#define FUSION_HEADING_REFERENCE_MAX_AGE_MS 30000U
#define FUSION_DUAL_MAX_ACCURACY_1E5DEG 500000U
#define FUSION_HEADING_RECOVERY_FIXES 5U
#define FUSION_HEADING_RECOVERY_DWELL_MS 4000U
#define FUSION_HEADING_RECOVERY_SPREAD_DEG 5.0F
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
#define FUSION_STATIC_EXIT_SPEED_MPS FUSION_STATIC_ENTER_SPEED_MPS
#define FUSION_STATIC_ENTER_GYRO_RPS 0.025F
#define FUSION_STATIC_EXIT_GYRO_RPS FUSION_STATIC_ENTER_GYRO_RPS
#define FUSION_STATIC_GNSS_DRIFT_M 0.50F
#define FUSION_STATIC_HARD_JUMP_M 3.0F
#define FUSION_DRIFT_MIN_GATE_M 0.50F
#define FUSION_DRIFT_HACC_SCALE 3.0F
#define FUSION_DRIFT_DISTANCE_SCALE 0.01F
#define FUSION_DRIFT_REJECT_COUNT 3U
#define FUSION_DRIFT_WINDOW_MS 1000U
#endif

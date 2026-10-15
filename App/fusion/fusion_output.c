#include "fusion_output.h"

static FusionPose_t current_pose;

uint8_t Fusion_GetPose(FusionPose_t *pose)
{
  if (pose == 0) {
    return 0U;
  }
  *pose = current_pose;
  return 1U;
}

void Fusion_Output_Update(const FusionPose_t *pose)
{
  if (pose != 0) {
    current_pose = *pose;
  }
}

const char *Fusion_Mode_Name(fusion_mode_t mode)
{
  switch (mode) {
  case FUSION_MODE_FULL:
    return "FULL";
  case FUSION_MODE_GNSS_IMU:
    return "GNSS_IMU";
  case FUSION_MODE_GNSS_WHEEL:
    return "GNSS_WHEEL";
  case FUSION_MODE_IMU_WHEEL:
    return "IMU_WHEEL";
  case FUSION_MODE_GNSS_ONLY:
    return "GNSS_ONLY";
  case FUSION_MODE_IMU_ONLY:
    return "IMU_ONLY";
  case FUSION_MODE_WHEEL_ONLY:
    return "WHEEL_ONLY";
  case FUSION_MODE_NO_SENSORS:
  default:
    return "NO_SENSORS";
  }
}

fusion_mode_t Fusion_SelectMode(uint8_t gnss_ok, uint8_t imu_ok, uint8_t wheel_ok)
{
  if (gnss_ok != 0U && imu_ok != 0U && wheel_ok != 0U) {
    return FUSION_MODE_FULL;
  }
  if (gnss_ok != 0U && imu_ok != 0U) {
    return FUSION_MODE_GNSS_IMU;
  }
  if (gnss_ok != 0U && wheel_ok != 0U) {
    return FUSION_MODE_GNSS_WHEEL;
  }
  if (imu_ok != 0U && wheel_ok != 0U) {
    return FUSION_MODE_IMU_WHEEL;
  }
  if (gnss_ok != 0U) {
    return FUSION_MODE_GNSS_ONLY;
  }
  if (imu_ok != 0U) {
    return FUSION_MODE_IMU_ONLY;
  }
  if (wheel_ok != 0U) {
    return FUSION_MODE_WHEEL_ONLY;
  }
  return FUSION_MODE_NO_SENSORS;
}

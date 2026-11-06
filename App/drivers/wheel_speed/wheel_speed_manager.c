#include "wheel_speed_manager.h"
#include "vehicle_can_config.h" /* Offline historical wheel selection only. */
#include <math.h>
#include <stdio.h>
#include <string.h>

static WheelSpeedData data;
static uint32_t diagnostic_seq;
static wheel_manager_state_t state;
static uint32_t loss_count, recovery_count, slip_bad_count[3], slip_good_count[3];
static float slip_gnss_speed, slip_gyro_z;
static uint8_t slip_gnss_valid, slip_gyro_valid, slip_state[3];

static uint8_t mismatch(float delta, float a, float b, float absolute_limit, float relative_limit)
{
  float scale = fmaxf(fmaxf(fabsf(a), fabsf(b)), WHEEL_DIAG_LOW_SPEED_MPS);
  return fabsf(delta) > absolute_limit && fabsf(delta) / scale > relative_limit;
}

static uint32_t age_sum(uint32_t a, uint32_t b)
{
  return b > UINT32_MAX - a ? UINT32_MAX : a + b;
}

void WheelSpeedManager_Init(void)
{
  memset(&data, 0, sizeof(data));
  diagnostic_seq=0U;
  state = WHEEL_STATE_PHYSICAL_ACTIVE;
  loss_count = recovery_count = 0U;
  memset(slip_bad_count,0,sizeof(slip_bad_count));
  memset(slip_good_count,0,sizeof(slip_good_count));
  memset(slip_state,0,sizeof(slip_state));
  slip_gnss_speed = slip_gyro_z = 0.0F;
  slip_gnss_valid = slip_gyro_valid = 0U;
}

void WheelSpeedManager_SetSlipContext(float gnss_speed_mps, uint8_t gnss_valid,
                                     float gyro_z_rps, uint8_t gyro_valid)
{
  slip_gnss_valid = gnss_valid && isfinite(gnss_speed_mps) && gnss_speed_mps >= 0.0F;
  slip_gyro_valid = gyro_valid && isfinite(gyro_z_rps);
  slip_gnss_speed = slip_gnss_valid ? gnss_speed_mps : 0.0F;
  slip_gyro_z = slip_gyro_valid ? gyro_z_rps : 0.0F;
}

void WheelSpeedManager_SetNavigationContext(uint32_t now, const gnss_sample_t *a,
                                             const gnss_sample_t *b, const imu_sample_t *imu)
{
  const gnss_sample_t *best=NULL;
  const gnss_sample_t *samples[2]={a,b};
  for (unsigned k=0;k<2U;++k) {
    const gnss_sample_t *g=samples[k];
    if (g && g->state==SENSOR_ONLINE && (uint32_t)(now-g->timestamp_ms)<=1500U &&
        g->ground_speed_valid && g->rtk_status && isfinite(g->ground_speed_mps) &&
        g->ground_speed_mps>=0.0F && isfinite(g->velocity_accuracy_mps) &&
        g->velocity_accuracy_mps>=0.0F && g->velocity_accuracy_mps<=0.3F &&
        (!best || g->velocity_accuracy_mps<best->velocity_accuracy_mps)) best=g;
  }
  uint8_t gyro_ok=(uint8_t)(imu && imu->state==SENSOR_ONLINE && imu->raw_valid &&
      (uint32_t)(now-imu->raw_timestamp_ms)<=100U);
  WheelSpeedManager_SetSlipContext(best ? best->ground_speed_mps : 0.0F,best!=NULL,
      imu ? imu->gyro_rps[2] : 0.0F,gyro_ok);
}

void WheelSpeedManager_Update(uint32_t now_ms, const PhysicalWheelSpeed *p,
                              const wheel_sample_t *c)
{
  memset(&data, 0, sizeof(data));
  data.timestamp_ms = now_ms;
  data.physical_age_ms = data.can_age_ms = UINT32_MAX;
  if (p != NULL) {
    uint32_t snapshot_age = now_ms - p->timestamp_ms;
    uint32_t left_age = age_sum(snapshot_age, p->age_ms_fl);
    uint32_t right_age = age_sum(snapshot_age, p->age_ms_fr);
    data.physical_fl_mps = isfinite(p->wheel_fl_mps) ? p->wheel_fl_mps : 0.0F;
    data.physical_fr_mps = isfinite(p->wheel_fr_mps) ? p->wheel_fr_mps : 0.0F;
    data.physical_fl_valid = p->wheel_valid_fl && isfinite(p->wheel_fl_mps) && snapshot_age <= PHYSICAL_WHEEL_DMA_TIMEOUT_MS && left_age < PHYSICAL_WHEEL_TIMEOUT_MS;
    data.physical_fr_valid = p->wheel_valid_fr && isfinite(p->wheel_fr_mps) && snapshot_age <= PHYSICAL_WHEEL_DMA_TIMEOUT_MS && right_age < PHYSICAL_WHEEL_TIMEOUT_MS;
    data.direction_mismatch = p->direction_mismatch ||
        (data.physical_fl_valid && data.physical_fr_valid &&
         data.physical_fl_mps * data.physical_fr_mps < 0.0F);
    data.physical_vehicle_speed_mps = isfinite(p->physical_vehicle_speed_mps) ? p->physical_vehicle_speed_mps : 0.0F;
    data.physical_valid = p->physical_valid && isfinite(p->physical_vehicle_speed_mps) &&
        (data.physical_fl_valid || data.physical_fr_valid) && !data.direction_mismatch;
    data.single_wheel_mode = data.physical_valid && (data.physical_fl_valid != data.physical_fr_valid);
    if (data.physical_valid) {
      data.physical_vehicle_speed_mps = data.physical_fl_valid && data.physical_fr_valid ?
          0.5F * data.physical_fl_mps + 0.5F * data.physical_fr_mps :
          data.physical_fl_valid ? data.physical_fl_mps : data.physical_fr_mps;
    } else data.physical_vehicle_speed_mps = 0.0F;
    if (data.physical_fl_valid) data.physical_age_ms = left_age;
    if (data.physical_fr_valid && (!data.physical_fl_valid || right_age > data.physical_age_ms)) data.physical_age_ms = right_age;
  }
  if (c != NULL) {
    data.can_vehicle_speed_mps = isfinite(c->linear_mps) ? c->linear_mps : 0.0F;
    /* Tick zero is a valid timestamp, including immediately after wrap. */
    data.can_age_ms = now_ms - c->timestamp_ms;
    data.can_valid = c->state == SENSOR_ONLINE && data.can_age_ms <= CAN_WHEEL_TIMEOUT_MS && isfinite(c->linear_mps);
  }

  data.lr_delta_mps = data.physical_fr_mps - data.physical_fl_mps;
  data.lr_delta_ratio = data.lr_delta_mps / fmaxf(fmaxf(fabsf(data.physical_fl_mps), fabsf(data.physical_fr_mps)), WHEEL_RATIO_DENOMINATOR_MPS);
  data.wheel_speed_mismatch = data.physical_fl_valid && data.physical_fr_valid &&
      mismatch(data.lr_delta_mps, data.physical_fl_mps, data.physical_fr_mps, WHEEL_LR_MISMATCH_ABS_MPS, WHEEL_LR_MISMATCH_RATIO);
  data.physical_can_delta_mps = data.physical_vehicle_speed_mps - data.can_vehicle_speed_mps;
  data.physical_can_mismatch = data.physical_valid && data.can_valid &&
      mismatch(data.physical_can_delta_mps, data.physical_vehicle_speed_mps, data.can_vehicle_speed_mps, WHEEL_PC_MISMATCH_ABS_MPS, WHEEL_PC_MISMATCH_RATIO);

  /* GNSS ground speed is unsigned; compare magnitudes while preserving the
     signed wheel speed for reverse dead reckoning. */
  float physical_magnitude = fabsf(data.physical_vehicle_speed_mps);
  if (data.physical_valid && slip_gnss_valid &&
      mismatch(physical_magnitude - slip_gnss_speed, physical_magnitude, slip_gnss_speed,
               WHEEL_GNSS_MISMATCH_ABS_MPS, WHEEL_GNSS_MISMATCH_RATIO))
    data.slip_reason |= WHEEL_SLIP_REASON_PHYSICAL_GNSS;
  if (data.physical_can_mismatch) {
    data.slip_reason |= WHEEL_SLIP_REASON_PHYSICAL_CAN;
    if (data.wheel_speed_mismatch && slip_gyro_valid && fabsf(slip_gyro_z) < WHEEL_SLIP_GYRO_TURN_RPS)
      data.slip_reason |= WHEEL_SLIP_REASON_LEFT_RIGHT;
  }
  if (!data.physical_valid || !slip_gnss_valid)
    data.slip_reason |= WHEEL_SLIP_REASON_SENSOR_INSUFFICIENT;

  if (data.physical_valid) {
    loss_count = 0U;
    if (state != WHEEL_STATE_PHYSICAL_ACTIVE) {
      if (++recovery_count >= PHYSICAL_RECOVERY_CONFIRM_COUNT) {
        state = WHEEL_STATE_PHYSICAL_ACTIVE;
        recovery_count = 0U;
      }
    } else recovery_count = 0U;
  } else {
    recovery_count = 0U;
    if (loss_count < PHYSICAL_LOSS_CONFIRM_COUNT) loss_count++;
    if (loss_count >= PHYSICAL_LOSS_CONFIRM_COUNT) state = data.can_valid ? WHEEL_STATE_CAN_FALLBACK : WHEEL_STATE_NO_WHEEL_SPEED;
  }
  if (state != WHEEL_STATE_PHYSICAL_ACTIVE) state = data.can_valid ? WHEEL_STATE_CAN_FALLBACK : WHEEL_STATE_NO_WHEEL_SPEED;

  if (state == WHEEL_STATE_PHYSICAL_ACTIVE && data.physical_valid) {
    data.timestamp_ms = p->timestamp_ms;
    data.timing=p->timing;
    data.source = WHEEL_SOURCE_PHYSICAL;
    data.vehicle_speed_mps = data.physical_vehicle_speed_mps;
    data.valid = 1U;
    data.quality = data.single_wheel_mode ? 1U : 2U;
  } else if (data.can_valid) {
    /* Never create an artificial no-wheel interval while physical-loss
     * hysteresis is counting and a fresh signed CAN measurement exists. */
    data.timestamp_ms = c->timestamp_ms;
    data.timing=c->timing;
    data.source = WHEEL_SOURCE_CAN;
    data.vehicle_speed_mps = data.can_vehicle_speed_mps;
    data.valid = 1U;
    data.quality = 1U;
  }
  data.timeout = !data.valid;
  float can_magnitude=fabsf(data.can_vehicle_speed_mps);
  if (data.can_valid && slip_gnss_valid &&
      mismatch(can_magnitude-slip_gnss_speed,can_magnitude,slip_gnss_speed,
               WHEEL_GNSS_MISMATCH_ABS_MPS,WHEEL_GNSS_MISMATCH_RATIO))
    data.slip_reason|=WHEEL_SLIP_REASON_CAN_GNSS;
  /* Keep diagnostic reasons for all sensors, but gate navigation using only
   * the selected source's evidence and latch. Physical loss does not transfer
   * its slip history to CAN, and CAN can clear using its own Doppler agreement. */
  unsigned id=(unsigned)data.source;
  uint8_t reasons=id==WHEEL_SOURCE_PHYSICAL ? (uint8_t)(data.slip_reason &
      (WHEEL_SLIP_REASON_PHYSICAL_GNSS|WHEEL_SLIP_REASON_PHYSICAL_CAN|WHEEL_SLIP_REASON_LEFT_RIGHT)) :
      id==WHEEL_SOURCE_CAN ? (uint8_t)(data.slip_reason&WHEEL_SLIP_REASON_CAN_GNSS) : 0U;
  uint8_t evidence=(uint8_t)(data.valid && slip_gnss_valid);
  if (reasons) {
    slip_good_count[id]=0U;
    if (slip_bad_count[id]<WHEEL_SLIP_CONFIRM_COUNT) slip_bad_count[id]++;
    if (slip_bad_count[id]>=WHEEL_SLIP_CONFIRM_COUNT) slip_state[id]=1U;
  } else if (evidence) {
    slip_bad_count[id]=0U;
    if (slip_good_count[id]<WHEEL_SLIP_CLEAR_COUNT) slip_good_count[id]++;
    if (slip_good_count[id]>=WHEEL_SLIP_CLEAR_COUNT) slip_state[id]=0U;
  } else {
    slip_good_count[id]=slip_bad_count[id]=0U;
  }
  data.slip_suspected=data.valid ? slip_state[id] : 0U;
}

void WheelSpeedManager_GetLatest(WheelSpeedData *out) { if (out != NULL) *out = data; }
wheel_manager_state_t WheelSpeedManager_State(void) { return state; }
const char *WheelSpeedManager_SourceName(wheel_source_t source)
{
  return source == WHEEL_SOURCE_PHYSICAL ? "PHYSICAL" : source == WHEEL_SOURCE_CAN ? "CAN" : "NONE";
}
void WheelSpeedManager_DiagnosticSnapshot(WheelSpeedData *out,float *gnss_speed,uint8_t *gnss_valid,uint32_t *sequence)
{
  if(out)*out=data;
  if(gnss_speed)*gnss_speed=slip_gnss_speed;
  if(gnss_valid)*gnss_valid=slip_gnss_valid;
  if(sequence)*sequence=diagnostic_seq++;
}
int WheelSpeedManager_DebugLine(uint32_t now_ms,char*buf,unsigned buflen){uint32_t seq=diagnostic_seq++;if(buf==NULL||buflen==0U)return 0;uint32_t selected_ts=data.valid?data.timestamp_ms:UINT32_MAX;uint32_t selected_age=data.valid?now_ms-data.timestamp_ms:UINT32_MAX;return snprintf(buf,buflen,"WHEEL,ts=%lu,seq=%lu,selected_ts=%lu,selected_age=%lu,selected_valid=%u,FL=%.3f,FR=%.3f,FL_VALID=%u,FR_VALID=%u,PHYSICAL=%.3f,CAN=%.3f,CAN_VALID=%u,GNSS_SPEED=%.3f,GNSS_SPEED_VALID=%u,OUT=%.3f,SRC=%s,SINGLE=%u,LR_DELTA=%.3f,LR_RATIO=%.3f,LR_MISMATCH=%u,PC_DELTA=%.3f,PC_MISMATCH=%u,SLIP_SUSPECTED=%u,SLIP_REASON=%u\r\n",(unsigned long)now_ms,(unsigned long)seq,(unsigned long)selected_ts,(unsigned long)selected_age,(unsigned)data.valid,(double)data.physical_fl_mps,(double)data.physical_fr_mps,(unsigned)data.physical_fl_valid,(unsigned)data.physical_fr_valid,(double)data.physical_vehicle_speed_mps,(double)data.can_vehicle_speed_mps,(unsigned)data.can_valid,(double)slip_gnss_speed,(unsigned)slip_gnss_valid,(double)data.vehicle_speed_mps,WheelSpeedManager_SourceName(data.source),(unsigned)data.single_wheel_mode,(double)data.lr_delta_mps,(double)data.lr_delta_ratio,(unsigned)data.wheel_speed_mismatch,(double)data.physical_can_delta_mps,(unsigned)data.physical_can_mismatch,(unsigned)data.slip_suspected,(unsigned)data.slip_reason);}

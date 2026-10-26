#include "fusion_aiding.h"
#include "fusion_nav_config.h"
#include <math.h>

void fusion_aiding_observe(fusion_aiding_t *s, const gnss_sample_t *g,
                          uint8_t usable, uint8_t initializing)
{
  if (!usable) {
    s->level=s->target=s->promotion_count=s->seen=0U;
    return;
  }
  if (s->seen && s->epoch_ms==g->timestamp_ms) return;
  uint32_t gap=g->timestamp_ms-s->epoch_ms;
  uint8_t target=(g->rtk_status==3U && g->horizontal_accuracy_m<=FUSION_AID_STRONG_HACC_M)
      ? FUSION_AID_STRONG : g->horizontal_accuracy_m<=FUSION_AID_NORMAL_HACC_M
      ? FUSION_AID_NORMAL : FUSION_AID_WEAK;
  if (!s->seen || gap>FUSION_GNSS_RECOVERY_MAX_GAP_MS) s->promotion_count=0U;
  s->seen=1U;s->epoch_ms=g->timestamp_ms;
  if (initializing || target<=s->level) {
    s->level=s->target=target;s->promotion_count=0U;
    return;
  }
  if (!s->level) s->level=FUSION_AID_WEAK;
  if (!s->promotion_count || s->target!=target) {
    s->promotion_ms=g->timestamp_ms;s->promotion_count=0U;
  }
  s->target=target;
  if (s->promotion_count<FUSION_AID_UPGRADE_FIXES) s->promotion_count++;
  if (s->promotion_count>=FUSION_AID_UPGRADE_FIXES &&
      (uint32_t)(g->timestamp_ms-s->promotion_ms)>=FUSION_AID_UPGRADE_DWELL_MS) {
    s->level=target;s->promotion_count=0U;
  }
}

uint32_t fusion_aiding_interval(uint8_t level)
{
  return level==FUSION_AID_STRONG ? 200U : level==FUSION_AID_NORMAL ? 1000U :
      level==FUSION_AID_WEAK ? 10000U : 0U;
}

/* Exact binary32 values of 1-powf(1-gain, dt/nominal_interval) for
 * HAL's integer dt=0..10ms. This fixed table removes powf from the 100Hz
 * path without new mutable state or a change to the time-equivalent curve.
 * Tests compare every entry against the original formula. */
static const float correction_gain[3][11]={
  {0.0F, 0x1.58p-18F, 0x1.58p-17F, 0x1.02p-16F, 0x1.58p-16F, 0x1.aep-16F, 0x1.02p-15F, 0x1.2dp-15F, 0x1.58p-15F, 0x1.83p-15F, 0x1.ae8p-15F},
  {0.0F, 0x1.d3ep-13F, 0x1.d3ep-12F, 0x1.5ed8p-11F, 0x1.d3cp-11F, 0x1.245p-10F, 0x1.5ebcp-10F, 0x1.9928p-10F, 0x1.d38cp-10F, 0x1.06f8p-9F, 0x1.2428p-9F},
  {0.0F, 0x1.571bp-8F, 0x1.5635p-7F, 0x1.fff78p-7F, 0x1.546b4p-6F, 0x1.a869cp-6F, 0x1.fbf7cp-6F, 0x1.278acp-5F, 0x1.50e2p-5F, 0x1.7a01ep-5F, 0x1.a2eaap-5F},
};
void fusion_aiding_correct(uint8_t level, uint32_t elapsed_ms, float east, float north,
                           float *prediction_east, float *prediction_north)
{
  if (!level || level>FUSION_AID_STRONG || !elapsed_ms) return;
  /* Nominal cadence shapes gain only. Actual receiver frequency cannot shrink
   * the rate budget; late releases discard excess time without a backlog. */
  uint32_t ms=elapsed_ms>10U?10U:elapsed_ms;
  float dt=(float)ms*0.001F;
  float gain=correction_gain[level-1U][ms];
  float rate=level==FUSION_AID_STRONG ? 2.0F : level==FUSION_AID_NORMAL ? 0.5F : 0.1F;
  float de=gain*(east-*prediction_east), dn=gain*(north-*prediction_north);
  float distance=hypotf(de,dn), budget=rate*dt;
  if (distance>budget && distance>0.0F) { de*=budget/distance;dn*=budget/distance; }
  *prediction_east+=de;*prediction_north+=dn;
}

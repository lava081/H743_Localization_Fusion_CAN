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

void fusion_aiding_correct(uint8_t level, float elapsed_s, float east, float north,
                           float *prediction_east, float *prediction_north)
{
  if (!level || !isfinite(elapsed_s) || elapsed_s<=0.0F) return;
  float gain=level==FUSION_AID_STRONG ? 0.65F : level==FUSION_AID_NORMAL ? 0.20F : 0.05F;
  float rate=level==FUSION_AID_STRONG ? 2.0F : level==FUSION_AID_NORMAL ? 0.5F : 0.1F;
  float dt=fminf(elapsed_s,0.001F*(float)fusion_aiding_interval(level));
  float de=gain*(east-*prediction_east), dn=gain*(north-*prediction_north);
  float distance=hypotf(de,dn), budget=rate*dt;
  if (distance>budget && distance>0.0F) { de*=budget/distance;dn*=budget/distance; }
  *prediction_east+=de;*prediction_north+=dn;
}

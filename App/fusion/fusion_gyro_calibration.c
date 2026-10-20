#include "fusion_gyro_calibration.h"
#include <math.h>
#include <string.h>

/* These are bounded adaptation policies, not measured sensor accuracy. A
 * constant antenna installation offset cancels in inter-epoch angle changes.
 * Only independent Fixed dual epochs <=0.2deg can train the observer. Float
 * remains eligible for the pre-existing heading aid, never for this learning. */
#define MIN_INTERVALS 8U
#define MAX_WINDOW_AGE_MS 60000U
#define MAX_RATE_CHANGE_DPS 0.3F
#define MIN_WINDOW_MS 7000U
#define MAX_ACCURACY_1E5DEG 20000U
#define MAX_BASELINE_CHANGE_MM 50U
#define MIN_SCALE 0.85F
#define MAX_SCALE 1.15F
#define MAX_BIAS_DPS 1.0F
#define MAX_RESIDUAL_DPS 0.5F
#define SCALE_SLEW_PER_S 0.002F
#define BIAS_SLEW_DPS_PER_S 0.02F

static float clamp(float x, float lo, float hi)
{
  return fmaxf(lo, fminf(hi, x));
}
void fusion_gyro_calibration_init(fusion_gyro_calibration_t *s)
{
  memset(s, 0, sizeof(*s));
  s->scale = 1.0F;
}
void fusion_gyro_calibration_break(fusion_gyro_calibration_t *s)
{
  /* A GNSS interruption invalidates candidates, not a learned IMU correction.
   * An IMU discontinuity calls init instead: the sensor may have restarted. */
  s->count = s->cursor = s->have_epoch = s->have_rate = s->stable_intervals = 0U;
}
float fusion_gyro_calibration_rate(const fusion_gyro_calibration_t *s, float raw_rate_dps)
{
  return s->scale * raw_rate_dps + s->bias_dps;
}
void fusion_gyro_calibration_observe(fusion_gyro_calibration_t *s, uint32_t epoch_ms,
                                    float raw_motion_deg, float heading_deg,
                                    uint32_t baseline_mm, uint32_t accuracy_1e5deg,
                                    uint8_t fixed, uint8_t usable)
{
  if (!usable || !fixed || accuracy_1e5deg > MAX_ACCURACY_1E5DEG ||
      !isfinite(raw_motion_deg) || !isfinite(heading_deg)) {
    fusion_gyro_calibration_break(s);
    return;
  }
  if (s->have_epoch && epoch_ms == s->previous_ms) return;
  uint32_t elapsed = epoch_ms - s->previous_ms;
  float raw_delta = remainderf(raw_motion_deg - s->previous_raw_deg, 360.0F);
  float reference_delta = remainderf(heading_deg - s->previous_heading_deg, 360.0F);
  uint32_t baseline_delta = baseline_mm > s->previous_baseline_mm ?
      baseline_mm - s->previous_baseline_mm : s->previous_baseline_mm - baseline_mm;
  uint8_t interval_ok = (uint8_t)(s->have_epoch && elapsed >= 500U && elapsed <= 1500U &&
      baseline_delta <= MAX_BASELINE_CHANGE_MM && fabsf(raw_delta) < 90.0F &&
      fabsf(reference_delta) < 90.0F &&
      fabsf(reference_delta - raw_delta) <= 2.0F + 0.25F * fabsf(raw_delta));
  if (!interval_ok) fusion_gyro_calibration_break(s);
  s->previous_ms = epoch_ms;
  s->previous_raw_deg = raw_motion_deg;
  s->previous_heading_deg = heading_deg;
  s->previous_baseline_mm = baseline_mm;
  s->have_epoch = 1U;
  if (!interval_ok) return;
  float seconds = (float)elapsed * 0.001F;
  float raw_rate=raw_delta/seconds, reference_rate=reference_delta/seconds;
  /* Receipt time is not the receiver measurement epoch. Reject rate
   * transitions for both sensors, then require three stable intervals before
   * using a plateau. This reduces transport-phase contamination; it does not
   * establish UTC synchronization or remove arbitrary receiver delay. */
  if (s->have_rate && fabsf(raw_rate-s->previous_raw_rate)<=MAX_RATE_CHANGE_DPS &&
      fabsf(reference_rate-s->previous_reference_rate)<=MAX_RATE_CHANGE_DPS) {
    if (s->stable_intervals<2U) s->stable_intervals++;
  } else s->stable_intervals=0U;
  s->have_rate=1U;s->previous_raw_rate=raw_rate;s->previous_reference_rate=reference_rate;
  if (s->stable_intervals<2U) return;
  unsigned oldest=s->count==FUSION_GYRO_CAL_WINDOW ? s->cursor:0U;
  if (s->count && (uint32_t)(epoch_ms-s->intervals[oldest].epoch_ms)>MAX_WINDOW_AGE_MS)
    s->count=s->cursor=0U;
  s->intervals[s->cursor] = (fusion_gyro_interval_t){raw_rate,
      reference_rate, elapsed, epoch_ms};
  s->cursor = (uint8_t)((s->cursor + 1U) % FUSION_GYRO_CAL_WINDOW);
  if (s->count < FUSION_GYRO_CAL_WINDOW) s->count++;
  if (s->count < MIN_INTERVALS) return;

  float sx = 0.0F, sy = 0.0F, sxx = 0.0F, sxy = 0.0F;
  uint32_t duration = 0U;
  for (unsigned i = 0U; i < s->count; ++i) {
    float x = s->intervals[i].raw_rate, y = s->intervals[i].reference_rate;
    sx += x; sy += y; sxx += x*x; sxy += x*y;
    duration += s->intervals[i].elapsed_ms;
  }
  if (duration < MIN_WINDOW_MS) return;
  float mx = sx / (float)s->count, my = sy / (float)s->count;
  float variance = sxx / (float)s->count - mx*mx;
  float scale = s->scale, bias;
  if (variance >= 4.0F) {
    scale = (sxy / (float)s->count - mx*my) / variance;
    bias = my - scale*mx;
  } else {
    /* Constant-rate turning cannot distinguish gyro scale from bias. Only
     * nearly straight intervals permit bias-only learning, also in motion. */
    if (fabsf(mx) > 0.5F || fabsf(my) > 0.2F || variance > 0.04F) return;
    bias = my - scale*mx;
  }
  float residual = 0.0F;
  for (unsigned i = 0U; i < s->count; ++i) {
    float e = scale*s->intervals[i].raw_rate + bias - s->intervals[i].reference_rate;
    residual += e*e;
  }
  residual = sqrtf(residual / (float)s->count);
  s->candidate_scale = scale; s->candidate_bias_dps = bias;
  s->residual_rms_dps = residual;
  if (!isfinite(scale) || !isfinite(bias) || !isfinite(residual) ||
      scale < MIN_SCALE || scale > MAX_SCALE || fabsf(bias) > MAX_BIAS_DPS ||
      residual > MAX_RESIDUAL_DPS) { s->rejected++; return; }
  /* No direct compass jump. Slew only the correction applied to future raw
   * gyro rates, with at most one second's adaptation after a late epoch. */
  seconds = fminf(seconds, 1.0F);
  s->scale += clamp(scale - s->scale, -SCALE_SLEW_PER_S*seconds, SCALE_SLEW_PER_S*seconds);
  s->bias_dps += clamp(bias - s->bias_dps, -BIAS_SLEW_DPS_PER_S*seconds, BIAS_SLEW_DPS_PER_S*seconds);
  s->calibrated = 1U; s->updates++;
}

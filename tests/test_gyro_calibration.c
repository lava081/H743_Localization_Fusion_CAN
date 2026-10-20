#include "fusion_gyro_calibration.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void close_to(float a, float b, float eps) { assert(fabsf(a-b)<=eps); }
static void sample(fusion_gyro_calibration_t *s, uint32_t ms, float raw, float ref)
{
  fusion_gyro_calibration_observe(s,ms,remainderf(raw,360),remainderf(ref+180,360),
                                 3200U,10000U,1U,1U);
}
static void learn(fusion_gyro_calibration_t *s, float scale, float bias)
{
  float raw=0, ref=0;
  sample(s,100U,raw,ref);
  for (unsigned i=1;i<=240;i++) {
    float rate=(float)((int)(((i-1)/4)%8)-4)*3.0F;
    raw+=rate;ref+=scale*rate+bias;
    float previous_scale=s->scale, previous_bias=s->bias_dps;
    sample(s,100U+1000U*i,raw,ref);
    assert(fabsf(s->scale-previous_scale)<=0.00201F);
    assert(fabsf(s->bias_dps-previous_bias)<=0.02001F);
  }
}
int main(void)
{
  fusion_gyro_calibration_t s;
  fusion_gyro_calibration_init(&s);
  /* Variable turns identify rate scale and bias; a constant 180deg antenna
   * convention cancels. Learning is independent of travel direction/speed. */
  learn(&s,1.08F,0.30F);
  assert(s.calibrated && s.updates>60);
  close_to(s.scale,1.08F,0.0001F);close_to(s.bias_dps,0.30F,0.0001F);
  close_to(fusion_gyro_calibration_rate(&s,-4),-4.02F,0.001F);
  float scale=s.scale,bias=s.bias_dps;
  fusion_gyro_calibration_break(&s);
  assert(!s.have_epoch && !s.count);
  close_to(s.scale,scale,0);close_to(s.bias_dps,bias,0);
  fusion_gyro_calibration_init(&s);
  assert(!s.calibrated);close_to(s.scale,1,0);close_to(s.bias_dps,0,0);

  /* Opposite scale and bias signs. */
  learn(&s,0.94F,-0.25F);
  close_to(s.scale,0.94F,0.0001F);close_to(s.bias_dps,-0.25F,0.0001F);

  /* A 400ms receiver phase delay contaminates transitions. Plateau gating
   * must reject those intervals and learn from settled turns in both signs. */
  fusion_gyro_calibration_init(&s);
  float delayed_raw=0, delayed_ref=0, previous_rate=-12;
  sample(&s,100,0,0);
  for (unsigned i=1;i<=360;i++) {
    float rate=(float)((int)(((i-1)/6)%8)-4)*3;
    delayed_raw+=rate;
    delayed_ref+=1.08F*(0.6F*rate+0.4F*previous_rate)+0.3F;
    sample(&s,100U+i*1000U,delayed_raw,delayed_ref);
    previous_rate=rate;
  }
  close_to(s.scale,1.08F,0.001F);close_to(s.bias_dps,0.3F,0.001F);
  fusion_gyro_calibration_init(&s);
  float changing_raw=0, changing_ref=0;
  sample(&s,100,0,0);
  for (unsigned i=1;i<=80;i++) {
    float rate=(i%2) ? 6:-6;
    changing_raw+=rate;changing_ref+=1.08F*rate+0.3F;
    sample(&s,100U+i*1000U,changing_raw,changing_ref);
  }
  assert(!s.calibrated && !s.count);

  /* Straight (including moving straight) allows bias-only, not scale. */
  fusion_gyro_calibration_init(&s);
  for (unsigned i=0;i<80;i++) sample(&s,100U+i*1000U,0.3F*i,0);
  close_to(s.scale,1,0);close_to(s.bias_dps,-0.3F,0.0001F);
  fusion_gyro_calibration_init(&s);
  for (unsigned i=0;i<80;i++) sample(&s,100U+i*1000U,5.0F*i,5.4F*i);
  assert(!s.calibrated); /* Constant-rate turn is unobservable. */

  /* Float, inaccurate Fixed and unusable data can never train. */
  for (unsigned quality=0;quality<3;quality++) {
    fusion_gyro_calibration_init(&s);
    for (unsigned i=0;i<80;i++)
      fusion_gyro_calibration_observe(&s,100U+i*1000U,0.3F*i,0,3200U,
          quality==1 ? 20001U:10000U,quality!=0,quality!=2);
    assert(!s.calibrated && !s.count);
  }
  /* Repeated epoch, too-short/long interval, baseline jump, invalid angle. */
  fusion_gyro_calibration_init(&s);sample(&s,100U,0,0);
  for (unsigned i=0;i<30;i++) sample(&s,100U,0,0);
  assert(!s.count);
  sample(&s,300U,0,0);assert(!s.count);
  sample(&s,2301U,0,0);assert(!s.count);
  sample(&s,3301U,0,0);assert(!s.count);
  fusion_gyro_calibration_observe(&s,4301U,0,180,3300U,10000U,1,1);
  assert(!s.count);
  sample(&s,5301U,NAN,0);assert(!s.have_epoch);
  sample(&s,6301U,0,0);sample(&s,7301U,0,40);assert(!s.count);
  /* Counter wrap uses monotonic unsigned elapsed time. */
  fusion_gyro_calibration_init(&s);
  for (unsigned i=0;i<80;i++) sample(&s,UINT32_MAX-3100U+i*1000U,0.3F*i,0);
  close_to(s.bias_dps,-0.3F,0.0001F);
  /* Implausible scale/bias and noisy references are rejected. */
  fusion_gyro_calibration_init(&s);learn(&s,1.20F,0);
  assert(!s.calibrated && s.rejected);
  fusion_gyro_calibration_init(&s);learn(&s,1.0F,1.2F);
  assert(!s.calibrated && s.rejected);
  fusion_gyro_calibration_init(&s);
  float raw=0,ref=0;sample(&s,100,raw,ref);
  for (unsigned i=1;i<80;i++) {
    float rate=(float)((int)(((i-1)/4)%8)-4)*3;
    raw+=rate;ref+=rate+(i%2 ? 1.5F:-1.5F);
    sample(&s,100U+i*1000U,raw,ref);
  }
  assert(!s.calibrated);
  puts("gyro calibration quality, observability, bounds, wraps and interruption checks passed");
  return 0;
}

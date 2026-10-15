#include "localization_text.h"
#include <math.h>
#include <stdio.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
static float localization_heading_deg(float yaw_rad)
{
  float deg = yaw_rad * (180.0F / (float)M_PI);
  if (!isfinite(deg)) return NAN;
  deg = fmodf(deg, 360.0F);
  if (deg < 0.0F) deg += 360.0F;
  return deg;
}

static float localization_speed_mps(const FusionPose_t *p)
{
  return p->vehicle_speed_mps;
}

static const char *localization_wheel_source(uint8_t source)
{
  return (source == 1U) ? "PHYSICAL" : ((source == 2U) ? "CAN" : "NONE");
}

/* nano.specs: %f/%lld unsupported — format fixed-point with digits only. */
static void localization_fmt_u64(char *buf, size_t buflen, size_t *used, unsigned long long v)
{
  char tmp[24];
  int n = 0;
  int i;

  if ((buf == NULL) || (buflen == 0U) || (used == NULL) || (*used >= buflen)) {
    return;
  }
  if (v == 0ULL) {
    tmp[n++] = '0';
  } else {
    while ((v > 0ULL) && (n < (int)sizeof(tmp))) {
      tmp[n++] = (char)('0' + (int)(v % 10ULL));
      v /= 10ULL;
    }
  }
  for (i = n - 1; i >= 0; --i) {
    if (*used + 1U >= buflen) {
      buf[*used] = '\0';
      return;
    }
    buf[(*used)++] = tmp[i];
  }
  buf[*used] = '\0';
}

void localization_fmt_fixed(char *buf, size_t buflen, double value, int decimals)
{
  unsigned long long scale;
  unsigned long long scaled;
  unsigned long long ip;
  unsigned long long fp;
  unsigned long long d;
  size_t used = 0U;
  int neg;
  int i;

  if ((buf == NULL) || (buflen == 0U)) {
    return;
  }
  buf[0] = '\0';
  if (!isfinite(value) || fabs(value) >= 1.0e9) return;
  if (decimals < 0) {
    decimals = 0;
  }
  if (decimals > 8) {
    decimals = 8;
  }

  scale = 1ULL;
  for (i = 0; i < decimals; ++i) {
    scale *= 10ULL;
  }

  neg = (value < 0.0) ? 1 : 0;
  if (neg != 0) {
    value = -value;
  }
  scaled = (unsigned long long)(value * (double)scale + 0.5);
  ip = scaled / scale;
  fp = scaled % scale;

  if (neg != 0) {
    if (used + 1U >= buflen) {
      return;
    }
    buf[used++] = '-';
    buf[used] = '\0';
  }
  localization_fmt_u64(buf, buflen, &used, ip);
  if (decimals <= 0) {
    return;
  }
  if (used + 1U >= buflen) {
    return;
  }
  buf[used++] = '.';
  buf[used] = '\0';
  for (d = scale / 10ULL; d >= 1ULL; d /= 10ULL) {
    if (used + 1U >= buflen) {
      break;
    }
    buf[used++] = (char)('0' + (int)((fp / d) % 10ULL));
  }
  buf[used] = '\0';
}

int localization_text_format(char *line, size_t capacity, const FusionPose_t *input,
                             float hd, uint8_t hv, float hf)
{
  if (!line || !capacity || !input) return 0;
  FusionPose_t p=*input;
  char lat_s[24],lon_s[24],alt_s[24],x_s[24],y_s[24],heading_s[24];
  char speed_s[24],acc_s[24],dual_s[24],fused_s[24];
  float speed;
  uint8_t valid;
  int n;
  lat_s[0] = '\0';
  lon_s[0] = '\0';
  alt_s[0] = '\0';
  x_s[0] = '\0';
  y_s[0] = '\0';
  heading_s[0] = '\0';
  speed_s[0] = '\0';
  acc_s[0] = '\0';
  localization_fmt_fixed(dual_s, sizeof(dual_s), (double)hd, 3);
  if (p.fused_heading_valid != 0U || (p.estimate_flags & FUSION_ESTIMATE_HEADING)) {
    localization_fmt_fixed(fused_s, sizeof(fused_s), (double)hf, 3);
  } else {
    fused_s[0] = '\0';
  }

  if (p.absolute_position_valid != 0U || (p.estimate_flags & FUSION_ESTIMATE_GEODETIC)) {
    localization_fmt_fixed(lat_s, sizeof(lat_s), p.latitude, 8);
    localization_fmt_fixed(lon_s, sizeof(lon_s), p.longitude, 8);
    localization_fmt_fixed(alt_s, sizeof(alt_s), (double)p.altitude, 3);
    localization_fmt_fixed(acc_s, sizeof(acc_s), (double)p.position_accuracy, 3);
  }

  if (p.position_valid != 0U || (p.estimate_flags & FUSION_ESTIMATE_LOCAL)) {
    localization_fmt_fixed(x_s, sizeof(x_s), (double)p.local_east_m, 3);
    localization_fmt_fixed(y_s, sizeof(y_s), (double)p.local_north_m, 3);
  }

  if (p.heading_valid != 0U || (p.estimate_flags & FUSION_ESTIMATE_HEADING)) {
    localization_fmt_fixed(heading_s, sizeof(heading_s), (double)localization_heading_deg(p.yaw), 3);
  }

  if (p.speed_valid != 0U || (p.estimate_flags & FUSION_ESTIMATE_SPEED)) {
    speed = localization_speed_mps(&p);
    localization_fmt_fixed(speed_s, sizeof(speed_s), (double)speed, 3);
  }

  valid = (p.position_valid != 0U) ? 1U : 0U;

  n = snprintf(line, capacity,
               "LOCALIZATION,ts=%lu,lat=%s,lon=%s,x=%s,y=%s,alt=%s,heading=%s,speed=%s,accuracy=%s,mode=%s,valid=%u,dual_heading=%s,dual_valid=%u,fused_heading=%s,coord=ENU,position_valid=%u,speed_valid=%u,wheel_valid=%u,wheel_source=%s,heading_valid=%u,fused_heading_valid=%u,absolute_position_valid=%u,rtk_status=%u\r\n",
               (unsigned long)p.timestamp_ms,
               lat_s,
               lon_s,
               x_s,
               y_s,
               alt_s,
               heading_s,
               speed_s,
               acc_s,
               Fusion_Mode_Name(p.mode),
               (unsigned)valid,dual_s,(unsigned)hv,fused_s,(unsigned)p.position_valid,(unsigned)p.speed_valid,(unsigned)p.wheel_valid,localization_wheel_source(p.wheel_source),(unsigned)p.heading_valid,(unsigned)p.fused_heading_valid,(unsigned)p.absolute_position_valid,(unsigned)p.fix_type);
  if (n <= 0 || (size_t)n >= capacity) { line[0]='\0'; return 0; }
  return n;
}

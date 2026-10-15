#include "fusion_dr.h"
#include <math.h>

#define PI 3.14159265358979323846
#define WGS84_A 6378137.0
#define WGS84_E2 6.69437999014e-3

void Fusion_Dr_Project(float speed_mps, float heading, float *east_mps, float *north_mps)
{
  if (east_mps != 0) *east_mps = speed_mps * sinf(heading);
  if (north_mps != 0) *north_mps = speed_mps * cosf(heading);
}

void Fusion_Dr_Integrate(float *east_m, float *north_m, float ve, float vn, float dt)
{
  if (east_m == 0 || north_m == 0 || !isfinite(*east_m) || !isfinite(*north_m) ||
      !isfinite(ve) || !isfinite(vn) || !isfinite(dt) || dt <= 0.0F) return;
  *east_m += ve * dt;
  *north_m += vn * dt;
}

float Fusion_WheelDistance_Step(float distance_m, float speed_mps, float dt)
{
  if (!isfinite(distance_m) || !isfinite(speed_mps) || !isfinite(dt) || dt <= 0.0F)
    return distance_m;
  return distance_m + fabsf(speed_mps) * dt;
}

void Fusion_Dr_LocalDeltaToEnu(float dx, float dy, float imu_yaw, float heading,
    double *east_m, double *north_m)
{
  double alpha = PI * 0.5 - (double)heading - (double)imu_yaw;
  double c = cos(alpha), s = sin(alpha);
  if (east_m != 0) *east_m = (double)dx * c - (double)dy * s;
  if (north_m != 0) *north_m = (double)dx * s + (double)dy * c;
}

static int radii(double latitude, double longitude, double *north_radius,
                 double *east_radius)
{
  double lat, sin_lat, w;
  if (!isfinite(latitude) || fabs(latitude) >= 89.9 ||
      !isfinite(longitude) || fabs(longitude) > 180.0) return 0;
  lat = latitude * (PI / 180.0);
  sin_lat = sin(lat);
  w = sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat);
  *north_radius = WGS84_A * (1.0 - WGS84_E2) / (w * w * w);
  *east_radius = WGS84_A * cos(lat) / w;
  return 1;
}

void Fusion_Dr_EnuToWgs84(double anchor_lat, double anchor_lon,
    double east_m, double north_m, double *latitude, double *longitude)
{
  double m, n, lat = NAN, lon = NAN;
  if (radii(anchor_lat, anchor_lon, &m, &n) && isfinite(east_m) && isfinite(north_m)) {
    lat = anchor_lat + north_m / m * (180.0 / PI);
    lon = remainder(anchor_lon + east_m / n * (180.0 / PI), 360.0);
    if (fabs(lat) >= 89.9) lat = lon = NAN;
  }
  if (latitude != 0) *latitude = lat;
  if (longitude != 0) *longitude = lon;
}

void Fusion_Dr_Wgs84ToEnu(double anchor_lat, double anchor_lon,
    double lat, double lon, double *east_m, double *north_m)
{
  double m, n, east = NAN, north = NAN;
  if (radii(anchor_lat, anchor_lon, &m, &n) && isfinite(lat) && fabs(lat) < 89.9 &&
      isfinite(lon) && fabs(lon) <= 180.0) {
    north = (lat - anchor_lat) * (PI / 180.0) * m;
    east = remainder(lon - anchor_lon, 360.0) * (PI / 180.0) * n;
  }
  if (east_m != 0) *east_m = east;
  if (north_m != 0) *north_m = north;
}

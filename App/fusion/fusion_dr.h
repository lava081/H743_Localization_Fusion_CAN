#ifndef FUSION_DR_H
#define FUSION_DR_H
#include <stdint.h>

/* Public navigation convention: yaw/heading is radians clockwise from North;
 * velocity_x/local_x is East, velocity_y/local_y is North. */
void Fusion_Dr_Project(float speed_mps, float heading_cw_north_rad, float *east_mps, float *north_mps);
void Fusion_Dr_Integrate(float *east_m, float *north_m, float east_mps, float north_mps, float dt);
float Fusion_WheelDistance_Step(float distance_m, float speed_mps, float dt);

/* Legacy pure geometry helper; local yaw is mathematical CCW in this function.
 * The pipeline uses direct ENU projection and does not apply a second rotation. */
void Fusion_Dr_LocalDeltaToEnu(float delta_x_m, float delta_y_m,
    float anchor_imu_yaw_rad, float anchor_heading_cw_north_rad,
    double *east_m, double *north_m);

/* WGS84 tangent-plane conversions. Invalid/non-finite/polar input produces NaN.
 * Intended for vehicle-scale offsets; this is not a global geodesic solution. */
void Fusion_Dr_EnuToWgs84(double anchor_lat_deg, double anchor_lon_deg,
    double east_m, double north_m, double *lat_deg, double *lon_deg);
void Fusion_Dr_Wgs84ToEnu(double anchor_lat_deg, double anchor_lon_deg,
    double lat_deg, double lon_deg, double *east_m, double *north_m);
#endif

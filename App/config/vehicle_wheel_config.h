#ifndef VEHICLE_WHEEL_CONFIG_H
#define VEHICLE_WHEEL_CONFIG_H
/* Tire OUTSIDE diameter is a compile-time constant. Production builds derive
 * it from the main host profile with WHEEL_PROFILE; the standalone/test default
 * is the same user-confirmed 0.650m. No startup transfer or runtime updates. */
#ifndef VEHICLE_WHEEL_OUTER_DIAMETER_M
#define VEHICLE_WHEEL_OUTER_DIAMETER_M 0.650F
#endif
#ifndef VEHICLE_WHEEL_RADIUS_M
#define VEHICLE_WHEEL_RADIUS_M (0.5F * VEHICLE_WHEEL_OUTER_DIAMETER_M)
#endif
#ifndef VEHICLE_PI_F
#define VEHICLE_PI_F 3.14159265358979323846F
#endif
#ifndef VEHICLE_WHEEL_CIRCUMFERENCE_M
#define VEHICLE_WHEEL_CIRCUMFERENCE_M (2.0F * VEHICLE_PI_F * VEHICLE_WHEEL_RADIUS_M)
#endif
/* User confirmed 80 teeth / 160 motion-event pulses per wheel revolution.
 * A recognized short/long encoded pulse is ONE event: its high and low
 * electrical transitions are framing, not two separate decoder counts. */
#define PHYSICAL_WHEEL_TEETH_PER_REV 80U
#define PHYSICAL_WHEEL_EVENTS_PER_TOOTH 2U
#define PHYSICAL_WHEEL_PULSES_PER_REV (PHYSICAL_WHEEL_TEETH_PER_REV * PHYSICAL_WHEEL_EVENTS_PER_TOOTH)
#define PHYSICAL_WHEEL_METERS_PER_PULSE (VEHICLE_WHEEL_CIRCUMFERENCE_M / (float)PHYSICAL_WHEEL_PULSES_PER_REV)
#endif

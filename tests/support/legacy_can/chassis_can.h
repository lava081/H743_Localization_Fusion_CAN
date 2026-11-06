#ifndef CHASSIS_CAN_H
#define CHASSIS_CAN_H
#include "fusion_types.h"
#include "vehicle_can_state.h"
#include <stddef.h>
#include <stdint.h>

/* Offline decoded-frame/geometry fixture only; no hardware or IRQ interface. */
void legacy_can_fixture_init(void);
void chassis_can_poll(uint32_t now_ms);
const wheel_sample_t *chassis_can_latest(void);
void chassis_can_inject_simulated(const wheel_sample_t *sample);
uint8_t chassis_can_speed_self_check(void);
int chassis_can_debug_line(uint32_t now_ms, char *buf, size_t buflen);
#endif

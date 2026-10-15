#ifndef SIMULATION_H
#define SIMULATION_H
#include <stdbool.h>
#include <stdint.h>
void simulation_set_enabled(bool enabled); bool simulation_is_enabled(void); void simulation_step_100hz(uint32_t now_ms);
#endif

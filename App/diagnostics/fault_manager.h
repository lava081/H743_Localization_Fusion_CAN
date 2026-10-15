#ifndef FAULT_MANAGER_H
#define FAULT_MANAGER_H
#include <stdint.h>
enum {FAULT_IMU_TIMEOUT=1U<<0,FAULT_GNSS_A_TIMEOUT=1U<<1,FAULT_GNSS_B_TIMEOUT=1U<<2,FAULT_CAN_TIMEOUT=1U<<3};
uint32_t fault_manager_update(void);
#endif

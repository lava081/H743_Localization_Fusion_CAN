#include "fault_manager.h"
#include "yb_mra02.h"
#include "zed_f9p.h"
#include "chassis_can.h"
uint32_t fault_manager_update(void){uint32_t f=0;if(yb_mra02_latest()->state==SENSOR_TIMEOUT)f|=FAULT_IMU_TIMEOUT;if(zed_f9p_latest(F9P_A)->state==SENSOR_TIMEOUT)f|=FAULT_GNSS_A_TIMEOUT;if(zed_f9p_latest(F9P_B)->state==SENSOR_TIMEOUT)f|=FAULT_GNSS_B_TIMEOUT;if(chassis_can_latest()->state==SENSOR_TIMEOUT)f|=FAULT_CAN_TIMEOUT;return f;}

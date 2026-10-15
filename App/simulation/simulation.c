#include "simulation.h"
#include "zed_f9p.h"
#include "chassis_can.h"
static bool enabled=true;
void simulation_set_enabled(bool e){enabled=e;} bool simulation_is_enabled(void){return enabled;}
void simulation_step_100hz(uint32_t now){
  if(!enabled)return;
  const double distance_m=(double)now*0.001;
  gnss_sample_t a={.timestamp_ms=now,.latitude_deg=31.2304000+distance_m/111320.0,.longitude_deg=121.4737000,.height_m=10.0F,.horizontal_accuracy_m=0.02F,.vertical_accuracy_m=0.04F,.heading_deg=0.0F,.rtk_status=2U,.state=SENSOR_ONLINE};
  gnss_sample_t b=a;b.latitude_deg-=1.0/111320.0;
  wheel_sample_t w={.timestamp_ms=now,.left_mps=1.0F,.right_mps=1.0F,.linear_mps=1.0F,.angular_rps=0.0F,.state=SENSOR_ONLINE};
  zed_f9p_inject_simulated(F9P_A,&a);zed_f9p_inject_simulated(F9P_B,&b);chassis_can_inject_simulated(&w);
  /* These are internal HIL values, not u-blox or vehicle CAN wire formats. */
}

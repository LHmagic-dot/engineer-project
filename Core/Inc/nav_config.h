#ifndef NAV_CONFIG_H
#define NAV_CONFIG_H
#include "nav_core.h"

/* Deliberately NOT measured: fill from the actual loaded chassis, then confirm.
 * Do not enable metric localization using guessed dimensions or axis signs.
 * Thresholds in Nav_DefaultConfig are initial tuning values, not accuracy specs.
 */
#define NAV_CALIBRATION_CONFIRMED 0
#define NAV_WHEEL_RADIUS_M       0.0f
#define NAV_HALF_WHEELBASE_M     0.0f
#define NAV_HALF_TRACK_M         0.0f
#define NAV_MOTOR_TO_WHEEL_RATIO 1.0f
#define NAV_ENCODER_COUNTS_REV   65536.0f /* Emm 0x36; X firmware requires 3600. */
#define NAV_READ_ONLY_POLL       1
#define NAV_MTF_ENABLED          0 /* Current remote tests: IMU + wheels only. */

static inline NavConfig Nav_ProjectConfig(void){
 NavConfig c;Nav_DefaultConfig(&c);
 c.calibrated=NAV_CALIBRATION_CONFIRMED!=0;
 c.flow_enabled=NAV_MTF_ENABLED!=0;
 c.radius_m=NAV_WHEEL_RADIUS_M;c.half_length_m=NAV_HALF_WHEELBASE_M;
 c.half_width_m=NAV_HALF_TRACK_M;c.gear_ratio=NAV_MOTOR_TO_WHEEL_RATIO;
 c.counts_per_rev=NAV_ENCODER_COUNTS_REV;
 /* LF=2, RF=3, LR=1, RR=4. Seeded from pc_tools/drive_config.json;
  * verify feedback polarity separately when calibrating; later PC changes
  * do NOT automatically update these firmware values. */
 c.wheel_sign[0]=1;c.wheel_sign[1]=-1;c.wheel_sign[2]=1;c.wheel_sign[3]=-1;
 /* imu_to_body: proper 3x3 rotation of sensor vectors into body axes.
  * flow_to_body: measured 2x2 axis mapping; flow lens must look down.
  * Identity matrices below are UNCONFIRMED until calibration is completed. */
 c.flow_rx_m=0.0f;c.flow_ry_m=0.0f; /* optical sensor location from chassis reference */
 c.flow_delay_ms=0; /* measured transport/processing delay, not module clock offset */
 return c;
}
#endif

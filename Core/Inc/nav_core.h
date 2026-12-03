#ifndef NAV_CORE_H
#define NAV_CORE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NAV_HISTORY 32u
enum {
 NAV_CAL_REQUIRED=1u, NAV_IMU_VALID=2u, NAV_WHEEL_VALID=4u,
 NAV_FLOW_VALID=8u, NAV_FUSED=16u, NAV_DEGRADED=32u,
 NAV_SLIP=64u, NAV_SLIP_UNKNOWN=128u, NAV_CONTINUITY_LOST=256u,
 NAV_POSE_VALID=512u, NAV_ENCODER_JUMP=1024u, NAV_IMU_JUMP=2048u, NAV_NONPLANAR=4096u,
 NAV_WHEEL_IMU=8192u
};
typedef struct {
 uint32_t device_ms,sample_ms,distance_mm;
 int16_t flow_x,flow_y;
 uint8_t strength,precision,tof_status,quality,flow_status,seq;
 bool restarted;
} NavFlow;
typedef struct {
 uint8_t bytes[27],used;
 bool have_time;
 uint32_t last_device_ms,last_rx_ms,good,bad_checksum,bad_header,duplicates,restarts;
} NavMicoParser;
typedef struct {uint32_t sample_ms;float accel_g[3],gyro_rad_s[3],q[4];} NavImu;
typedef struct {
 bool calibrated,flow_enabled;
 float radius_m,half_length_m,half_width_m,gear_ratio,counts_per_rev;
 int8_t wheel_sign[4]; /* LF, RF, LR, RR; independently verify encoder polarity. */
 float lateral_sign,imu_to_body[9],flow_to_body[4],gyro_bias[3];
 float flow_rx_m,flow_ry_m,min_height_m,max_height_m,max_speed_mps;
 float max_tilt_rad,max_tilt_rate,max_yaw_rate,slip_threshold_mps,slip_yaw_rad_s;
 float flow_weight,yaw_correction;
 uint32_t imu_age_ms,motion_age_ms,sync_ms,flow_delay_ms;
 uint8_t min_quality,slip_on_frames,slip_off_frames;
} NavConfig;
typedef struct {uint32_t ms;float yaw,roll,pitch,gyro[3];bool valid;} NavAttitude;
typedef struct {uint32_t ms;float vx,vy,wz,wheel[4];bool valid;} NavWheelMotion;
typedef struct {
 int64_t counts;uint32_t rx_ms,mid_ms;float speed;
 bool baseline,valid,updated;
} NavWheel;
typedef struct {
 uint32_t flags,sample_ms,imu_rx_ms,flow_rx_ms,wheel_rx_ms;
 float x_m,y_m,yaw_rad,vx_mps,vy_mps,wz_rad_s;
 float wheel_vx,wheel_vy,flow_vx,flow_vy,slip_residual,wheel_residual[4];
 uint32_t encoder_jumps,imu_rejected,flow_rejected;
} NavOutput;
typedef struct {
 NavConfig cfg;NavOutput out;NavWheel wheels[4];
 NavAttitude attitudes[NAV_HISTORY],attitude;
 NavWheelMotion motions[NAV_HISTORY],motion;
 NavFlow flow;uint8_t ai,wi;
 uint32_t last_step_ms,last_yaw_ms,flow_processed_ms,last_comparison_ms,flow_valid_ms;
 float flow_vx,flow_vy,yaw_offset;
 uint8_t slip_on,slip_off;
 bool clock_started,pose_started,have_flow,flow_valid,slip,continuity_lost;
} NavState;

bool Nav_MicoByte(NavMicoParser*,uint8_t,uint32_t,NavFlow*);
bool Nav_DecodeEncoder(const uint8_t*,size_t,int64_t*);
bool Nav_DecodeImu(const uint8_t*,size_t,uint32_t,NavImu*);
void Nav_DefaultConfig(NavConfig*);
bool Nav_ConfigValid(const NavConfig*);
bool Nav_WheelKinematics(const NavConfig*,const float[4],float*,float*,float*);
void Nav_Init(NavState*,const NavConfig*);
void Nav_PushImu(NavState*,const NavImu*);
void Nav_PushWheel(NavState*,unsigned,int64_t,uint32_t);
void Nav_PushFlow(NavState*,const NavFlow*);
void Nav_InvalidateWheels(NavState*);
void Nav_Step(NavState*,uint32_t);
#endif

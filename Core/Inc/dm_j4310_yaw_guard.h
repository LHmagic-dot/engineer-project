#ifndef DM_J4310_YAW_GUARD_H
#define DM_J4310_YAW_GUARD_H
#include "yaw_point_plan.h"
#include "competition_arm.h"
#include "velocity_reference.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifndef RC_YAW_NATIVE_KI_TUNING
#define RC_YAW_NATIVE_KI_TUNING 0
#endif
#ifndef RC_YAW_NATIVE_KI_ASR
#define RC_YAW_NATIVE_KI_ASR .001f
#endif
#ifndef RC_YAW_NATIVE_KP_TUNING
#define RC_YAW_NATIVE_KP_TUNING 0
#endif
#ifndef RC_YAW_NATIVE_KP_ASR
#define RC_YAW_NATIVE_KP_ASR .00744f
#endif

#ifndef RC_YAW_NATIVE_SPEED_SERVO
#define RC_YAW_NATIVE_SPEED_SERVO 0
#endif
#ifndef RC_YAW_NATIVE_BW_TUNING
#define RC_YAW_NATIVE_BW_TUNING 0
#endif
#ifndef RC_YAW_NATIVE_BW_HZ
#define RC_YAW_NATIVE_BW_HZ 80.0f
#endif
#ifndef RC_YAW_TELEOP_VELOCITY
#define RC_YAW_TELEOP_VELOCITY 0
#endif
#ifndef RC_YAW_POINT_DELAY_MS
#define RC_YAW_POINT_DELAY_MS 0
#endif
#if RC_YAW_POINT_DELAY_MS > 30
#error "Point command prediction is limited to one control-gap window"
#endif
#ifndef RC_YAW_HIGH_SPEED_TRIAL
#define RC_YAW_HIGH_SPEED_TRIAL 0
#endif
#ifndef RC_YAW_HIGH_SPEED_OPERATION
#define RC_YAW_HIGH_SPEED_OPERATION 0
#endif
#define DM_HIGH_SPEED_ENABLED (RC_YAW_HIGH_SPEED_TRIAL || RC_YAW_HIGH_SPEED_OPERATION)
#ifndef RC_YAW_COMMISSIONING
#define RC_YAW_COMMISSIONING 0
#endif
#if RC_YAW_TELEOP_VELOCITY && !RC_YAW_NATIVE_SPEED_SERVO
#error "Teleop velocity path requires native speed mode3"
#endif
#if DM_HIGH_SPEED_ENABLED && !RC_YAW_NATIVE_SPEED_SERVO
#error "High-speed commissioning requires native speed mode3"
#endif
#define DM_NATIVE_MODE (RC_YAW_NATIVE_SPEED_SERVO ? 3u : 2u)

enum {
 DM_PERIOD_MS=10,DM_FEEDBACK_MS=100,DM_PARAM_MS=150,DM_START_MS=200,
 DM_MAX_GAP_MS=30,DM_RAMP_MS=2000,DM_HOLD_MS=5000,DM_STOP_MS=1000,
 DM_SETTLE_MS=1500,DM_STABLE_MS=200,DM_TIMEOUT_COUNTS=2000,
 DM_TRIAL_ENABLE_MS=1800, DM_HIGH_TRIAL_RUN_MS=625
};
#define DM_TRACK_RAD 0.1f
#define DM_PMAX_MARGIN_RAD 0.5f
#define DM_TORQUE_LIMIT_NM 1.5f
#if RC_COMPETITION_ARM
#define DM_RAW_SPEED_LIMIT_RAD_S 1.95f
#define DM_COMMAND_LIMIT_RAD_S 1.50f
#define DM_NATIVE_ACCEL_SETTING .045f
/* Register 6 is before the verified 10:1 reduction. Register 0x16 is
 * the magnitude of the signed feedback range, including overspeed. */
#define DM_NATIVE_MAX_SPEED_SETTING 15.0f
#define DM_FEEDBACK_RANGE_RAD_S 2.5f
#else
#define DM_FEEDBACK_RANGE_RAD_S 1.0f
#define DM_RAW_SPEED_LIMIT_RAD_S (DM_HIGH_SPEED_ENABLED ? .65f : .15f)
#define DM_COMMAND_LIMIT_RAD_S (DM_HIGH_SPEED_ENABLED ? .5f : .1f)
#define DM_NATIVE_ACCEL_SETTING (DM_HIGH_SPEED_ENABLED ? .01875f : .004f)
#define DM_NATIVE_MAX_SPEED_SETTING (DM_HIGH_SPEED_ENABLED ? 6.0f : 1.2f)
#endif
#define DM_TRIAL_TRAVEL_RAD (DM_HIGH_SPEED_ENABLED ? .315f : .12f)

typedef struct {uint16_t id;uint8_t len;uint8_t data[8];} DM_Frame;
typedef struct {float pmax,vmax,tmax;} DM_Limits;
typedef struct {float position,velocity,torque;uint8_t status,mos_c,rotor_c;} DM_Feedback;
typedef struct {
 uint16_t motor_id,master_id;
 float velocity;
 float kp,kd; /* Deprecated compatibility fields; native gains are read-only. */
 float current_fraction;
 bool supply_24v_verified; /* Variant metadata; does not lower the20V supply minimum. */
} DM_Config;
typedef enum {
 DM_IDLE,DM_PRECHECK,DM_WAIT_DISABLED,DM_WAIT_PRIMED,DM_WAIT_ENABLED,
 DM_RUNNING,DM_STOPPING,DM_SETTLING,DM_WAIT_OFF,DM_DONE,DM_FAULT,DM_HOLDING
} DM_State;
typedef enum {
 DM_OK,DM_BAD_CONFIG,DM_PARAMETER_TIMEOUT,DM_BAD_PARAMETER,DM_NO_FEEDBACK,
 DM_MOTOR_ERROR,DM_TOO_FAST,DM_TOO_FAR,DM_TOO_HOT,DM_LOOP_LATE,DM_TX_ERROR,
 DM_EMERGENCY,DM_SENSOR_JUMP,DM_STOP_TIMEOUT,DM_TRACKING,DM_OVER_TORQUE,DM_OFF_MOVING
} DM_Fault;
typedef bool (*DM_Send)(void *user,const DM_Frame *frame);
typedef struct {
 DM_Config config;DM_Limits limits;DM_Send send;void *user;
 DM_State state;DM_Fault fault;DM_Feedback feedback;
 bool armed,waiting,have_feedback,have_position,stable;
 uint8_t step;
 uint32_t now,state_at,last_poll,last_tx,last_rx,request_at;
 uint32_t run_at,stable_at,target_at;
 float command_velocity,stop_velocity,previous_position,travel,current_limit;
 float target_position,fault_velocity,supply_uv,supply_voltage;
 uint8_t parameter_register;uint32_t parameter_bits,parameter_at;
 bool manual,manual_cancel;float manual_velocity;uint32_t manual_ms;
 /* Observed/verified driver mode, never inferred from outgoing frame format. */
 uint8_t mode;bool mode_verified,mode_uncertain,prepared,prepare_only,intent_latched;
 float gear_ratio,native_speed_kp,native_speed_ki,native_position_kp,native_position_ki;
 float native_damping,native_filter_bw,native_accel,native_decel,native_max_speed;
 float final_target,pre_disable_error,post_disable_error,settle_tolerance;
 uint32_t stop_duration_ms,stop_budget_ms;
 uint32_t trial_pending_ms,trial_run_ms;
 YP_Plan point_plan;bool point_pending,point_active;
 bool point_hold,point_arrived,jog_hold;
 bool recheck_jog; /* Same-session precheck retry, never a motion request. */
 bool linked_reversal; /* Only a new low-speed intent from a confirmed jog hold. */
 uint32_t command_history_at[4];float command_history_v[4];
 uint8_t command_history_count,command_history_head;
 /* Bounded load relief in low-speed EN1 jogs. Reset on a fresh intent. */
 float lag_trim,lag_debt;uint32_t lag_at;bool lag_active;
 VR_State remote_filter;
 float trial_origin;
 bool trial_dwell_complete;
 /* Transaction and proof bookkeeping; callers must not mutate these fields. */
 uint8_t phase,write_index,request_opcode,request_register,candidate_mask,stop_candidate,zero_samples;
 uint32_t request_bits,proof_after,zero_at,prime_at,enabled_at,stop_started;
 uint32_t wanted[10];
 bool proof_tx,prime_sent,write_ack,trial_window_active;
 float stop_start_position,servo_velocity;
 uint32_t servo_at;
} DM_Controller;

uint16_t DM_ControlId(uint16_t motor_id,uint8_t mode);
bool DM_PackPositionVelocity(uint16_t motor_id,float position,float positive_speed_limit,DM_Frame *out);
bool DM_PackVelocity(uint16_t motor_id,float velocity,DM_Frame *out);
bool DM_IsParameterReply(const DM_Controller *m,const DM_Frame *frame);
bool DM_DecodeFeedback(const DM_Frame *frame,uint16_t motor_id,uint16_t master_id,DM_Limits limits,DM_Feedback *out);
bool DM_UsesPositionTarget(const DM_Controller *m);
float DM_Smooth(float fraction);
float DM_ProfileVelocity(uint32_t elapsed_ms,float velocity);
void DM_Init(DM_Controller *m,DM_Config config,DM_Send send,void *user);
bool DM_Arm(DM_Controller *m);
bool DM_Start(DM_Controller *m,uint32_t now);
/* Disabled-only RAM preparation through confirmed selected native mode; never enables. */
bool DM_Prepare(DM_Controller *m,uint32_t now);
/* One-shot diagnostic intent; requires fresh (<100ms), disabled/zero DONE.
 * Pure RAM setter. Ordinary prepare preserves pending; reset clears it. */
bool DM_SetManualTrial(DM_Controller *m,uint32_t run_ms,uint32_t now);
bool DM_SetPointTrial(DM_Controller *m,float relative_radians,uint32_t now);
/* Position-purpose interface: retains enabled encoder hold after arrival.
 * The active command lease and all feedback supervision remain required. */
bool DM_SetPointHold(DM_Controller *m,float relative_radians,uint32_t now);
bool DM_TrialIntentValid(const DM_Controller *m,uint32_t run_ms);
/* Read-only integral of successfully submitted commands over a recent window. */
float DM_CommandAdvance(const DM_Controller *m,uint32_t now,uint32_t window_ms);
void DM_Stop(DM_Controller *m,uint32_t now);
void DM_Emergency(DM_Controller *m,DM_Fault fault,uint32_t now);
void DM_OnFrame(DM_Controller *m,const DM_Frame *frame,uint32_t now);
/* Keyboard release only. The outer lease must come from accepted vectors. */
bool DM_ReleaseJog(DM_Controller *m,uint32_t now);
bool DM_JogSettled(const DM_Controller *m,uint32_t now);
void DM_RenewJogHold(DM_Controller *m,uint32_t now);
void DM_Poll(DM_Controller *m,uint32_t now);
bool DM_Reset(DM_Controller *m);
bool DM_CancelManual(DM_Controller *m,uint32_t now);
bool DM_ManualJog(DM_Controller *m,float velocity,uint32_t now);
bool DM_RetryLinkedJog(DM_Controller *m,float velocity,uint32_t now);
bool DM_Active(const DM_Controller *m);
const char *DM_StateName(DM_State state);
const char *DM_FaultName(DM_Fault fault);
#endif

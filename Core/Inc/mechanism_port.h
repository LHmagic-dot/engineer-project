#ifndef MECHANISM_PORT_H
#define MECHANISM_PORT_H
#include "can_bridge.h"
/* Read-only snapshot of live CAN2 feedback. Never clears faults or commands motion. */
typedef struct {
 uint8_t port_fault,can2_fault,can_fault_code,can_fault_owner,can_fault_command;
 uint32_t can_fault_tick,can_fault_age,can_fault_esr,can_fault_tsr;
 uint8_t position_loop_mask;int16_t command_rpm10[2];int32_t position_error_mdeg[2];
 uint8_t fault_reason,fault_axis;int16_t fault_speed,fault_command;
 uint8_t step_stopping;      /* per-axis stop proof still pending */
 uint8_t zero_samples[2];
 uint32_t moving_samples; /* count of matched nonzero K/L speed replies since init */
 uint8_t speed_valid,pos_valid; /* bit per axis: fresh matched 0x35 / 0x36 reply */
 int16_t speed_rpm10[2];      /* signed 0.1 rpm */
 uint32_t pos_mag[2];         /* raw 0.1 deg magnitude (full 32-bit range) */
 uint8_t pos_negative[2];     /* 0x36 sign flag, magnitude kept separately */
 uint32_t speed_at[2],pos_at[2]; /* accepted-reply timestamps */
 bool extension_speed_observed_valid;int16_t extension_speed_observed_rpm10;uint32_t extension_speed_observed_at;
 bool extension_current_valid;
 uint16_t extension_current_ma;
 uint32_t extension_current_at;
 uint8_t yaw_state,yaw_fault,yaw_have_feedback;
 uint8_t yaw_mode,yaw_mode_verified;
 int32_t yaw_target_urad,yaw_error_urad,yaw_hold_error_urad,yaw_off_error_urad;
 int32_t yaw_position_mrad,yaw_velocity_mrad_s,yaw_torque_mnm,yaw_fault_velocity_mrad_s;
 int32_t yaw_target_mrad,yaw_command_mrad_s,yaw_error_mrad;
 int32_t yaw_peak_urad_s;
 float yaw_command_limit,yaw_raw_speed_limit,yaw_trial_travel_limit;
 float yaw_gear_ratio,yaw_native_accel,yaw_native_decel,yaw_native_max_speed;
 float yaw_speed_kp,yaw_speed_ki,yaw_position_kp,yaw_position_ki,yaw_damping,yaw_filter_bw;
 uint32_t yaw_stop_duration_ms,yaw_stop_budget_ms;
 uint32_t yaw_trial_pending_ms,yaw_trial_run_ms,yaw_trial_limit_ms,yaw_run_at,yaw_enabled_at;
 uint8_t yaw_trial_window_active,yaw_trial_dwell_complete,yaw_positioning,yaw_point,yaw_remote;
 int32_t yaw_point_delta_urad;
 uint32_t yaw_point_delay_ms;
 uint8_t yaw_holding,yaw_arrived;
 float yaw_settle_tolerance;
 uint32_t yaw_trial_stop_at;
 uint32_t yaw_last_rx;
 int32_t yaw_supply_uv_mv,yaw_supply_mv; /* -1 if unavailable/non-finite */
 uint8_t yaw_parameter_register;
 uint32_t yaw_parameter_bits,yaw_parameter_at;
} MP_Diagnostics;
enum { MP_YAW_TRACE_CAPACITY=256, MP_YAW_TRACE_POST=20 };
typedef enum { MP_YAW_TRACE_NONE,MP_YAW_TRACE_POST_DONE,MP_YAW_TRACE_DONE,MP_YAW_TRACE_FAULT } MP_YawTraceFreeze;
/* Micro-units: rad, rad/s, Nm multiplied by 1000000. tx_at is successful
 * mailbox submission, not TXOK or motor execution. Snapshot precedes RX handling. */
typedef struct {
 uint32_t at,tx_at;
 int32_t position_urad,velocity_urad_s,torque_unm,target_urad,command_urad_s;
 uint8_t tx[8],tx_valid,status;
 uint16_t tx_id;
} MP_YawTraceEntry;
typedef struct {
 uint32_t session,total,trigger_at;
 int32_t peak_velocity_urad_s;
 uint16_t count,trigger_index;
 uint8_t triggered,post_left,frozen,reason;
} MP_YawTraceInfo;
/* Oldest-first indices; stopped-only, immutable reads. UR does not erase data. */
bool MP_GetYawTraceInfo(MP_YawTraceInfo *info);
bool MP_GetYawTraceEntry(unsigned index,MP_YawTraceEntry *entry);
/* Temporary one-shot unloaded service, removed after the calibration session. */
typedef struct {
 uint8_t state,active,tx_complete,ack,health_flags,zero_samples;
 int16_t speed_rpm10;
 uint32_t elapsed_ms,quiet_ms,health_at,speed_at;
} MP_CalibrationStatus;
bool MP_StartCalibration(uint32_t now);
void MP_GetCalibration(MP_CalibrationStatus *status,uint32_t now);
void MP_Init(void);
void MP_Service(uint32_t now);
void MP_OnCan(const CanFrame_t *frame,uint32_t now);
void MP_GetDiagnostics(MP_Diagnostics *diagnostics,uint32_t now);
typedef struct {
 uint8_t state,fault,valid,holding,arrived;
 int32_t goal_urad,error_urad,velocity_mrad_s;uint32_t feedback_at;
} MP_YawPointStatus;
/* Pure snapshot: no CAN queries, output dispatch or controller advancement. */
void MP_GetYawPointStatus(MP_YawPointStatus *status,uint32_t now);
uint8_t MP_ReadyMask(uint32_t now);
void MP_Limits(uint8_t *negative,uint8_t *positive);
bool MP_Output(void *context,unsigned axis,int16_t effort);
bool MP_ChassisStill(uint32_t now);
bool MP_ChassisLinked(uint32_t now);
typedef struct { const char *why; unsigned wheel,rpm; uint32_t age; } MP_ChassisIssue;
MP_ChassisIssue MP_LastChassisIssue(void);
bool MP_ChassisStoppedSince(uint32_t now,uint32_t since);
bool MP_VerifyYawStopped(uint32_t now);
bool MP_SetYawTrial(uint32_t run_ms,uint32_t now);
bool MP_SetYawPointTrial(float delta,uint32_t now);
bool MP_SetYawPointHold(float delta,uint32_t now);
uint32_t MP_YawTrialLimit(void);
uint8_t MP_YawControlMode(void);
uint32_t MP_YawRequiredTrialRun(void);
bool MP_QueryYawReadback(uint8_t reg,uint32_t now);
bool MP_GetYawReadback(uint8_t *reg,uint32_t *raw,uint32_t *at,uint32_t now);
uint32_t MP_YawTrialPendingMs(uint32_t now);
bool MP_YawTrialIntentValid(uint32_t run_ms);
bool MP_SetExtendMode(bool closed,uint32_t now);
bool MP_SetExtendRigidity(uint16_t coefficient,uint32_t now);
unsigned MP_GetModeWriteState(void);
unsigned MP_GetMotorInfoSize(void);
bool MP_SetExtendKi(uint8_t ki,uint32_t now);
unsigned MP_GetPidReject(void);
bool MP_GetPidWriteAck(void);
bool MP_QueryMotorInfo(unsigned axis,unsigned opcode,uint32_t now);
bool MP_GetMotorInfo(unsigned *axis,unsigned *opcode,uint8_t bytes[5],uint32_t *at);
bool MP_QuerySystem(unsigned axis,uint32_t now);
bool MP_GetSystem(unsigned *axis,uint8_t bytes[35],uint32_t *at);
bool MP_QueryConfig(unsigned axis,uint32_t now);
bool MP_GetConfig(unsigned *axis,uint8_t bytes[35],uint32_t *at);
bool MP_QueryPid(unsigned axis,uint32_t now);
bool MP_GetPid(unsigned *axis,uint32_t values[4],uint32_t *at);
void MP_SetParallelMonitor(bool enabled);
void MP_SetJogLease(bool allow,uint32_t now);
bool MP_JogHolding(void);
uint8_t MP_StoppedMask(uint32_t now);
bool MP_Busy(void);
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
bool MP_ColdReadClosing(void);
#endif
bool MP_Fault(void);
bool MP_Reset(void);
bool MP_CanKeepPreparation(uint32_t now,uint32_t since);
void MP_StopAll(void);
void MP_EmergencyStop(uint32_t now);
/* Explicit operator preparation: stop confirmation precedes stepper enable. */
bool MP_EnableAxis(unsigned axis,uint32_t now);
#endif

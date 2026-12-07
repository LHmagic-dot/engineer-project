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
 int32_t yaw_position_mrad,yaw_velocity_mrad_s,yaw_torque_mnm,yaw_fault_velocity_mrad_s;
 uint32_t yaw_last_rx;
 int32_t yaw_supply_uv_mv,yaw_supply_mv; /* -1 if unavailable/non-finite */
 uint8_t yaw_parameter_register;
 uint32_t yaw_parameter_bits,yaw_parameter_at;
} MP_Diagnostics;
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
uint8_t MP_ReadyMask(uint32_t now);
void MP_Limits(uint8_t *negative,uint8_t *positive);
bool MP_Output(void *context,unsigned axis,int16_t effort);
bool MP_ChassisStill(uint32_t now);
bool MP_ChassisStoppedSince(uint32_t now,uint32_t since);
bool MP_VerifyYawStopped(uint32_t now);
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
uint8_t MP_StoppedMask(uint32_t now);
bool MP_Busy(void);
bool MP_Fault(void);
bool MP_Reset(void);
void MP_StopAll(void);
/* Explicit operator preparation: stop confirmation precedes stepper enable. */
bool MP_EnableAxis(unsigned axis,uint32_t now);
#endif

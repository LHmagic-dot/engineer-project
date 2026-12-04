#ifndef MECHANISM_PORT_H
#define MECHANISM_PORT_H
#include "can_bridge.h"
/* Read-only snapshot of live CAN2 feedback. Never clears faults or commands motion. */
typedef struct {
 uint8_t port_fault,can2_fault;
 uint8_t step_stopping;      /* per-axis stop proof still pending */
 uint8_t zero_samples[2];
 uint8_t speed_valid,pos_valid; /* bit per axis: fresh matched 0x35 / 0x36 reply */
 int16_t speed_rpm10[2];      /* signed 0.1 rpm */
 uint32_t pos_mag[2];         /* raw 0.1 deg magnitude (full 32-bit range) */
 uint8_t pos_negative[2];     /* 0x36 sign flag, magnitude kept separately */
 uint32_t speed_at[2],pos_at[2]; /* accepted-reply timestamps */
 uint8_t yaw_state,yaw_fault,yaw_have_feedback;
 int32_t yaw_position_mrad,yaw_velocity_mrad_s,yaw_torque_mnm;
 uint32_t yaw_last_rx;
 int32_t yaw_supply_uv_mv,yaw_supply_mv; /* -1 if unavailable/non-finite */
 uint8_t yaw_parameter_register;
 uint32_t yaw_parameter_bits,yaw_parameter_at;
} MP_Diagnostics;
void MP_Init(void);
void MP_Service(uint32_t now);
void MP_OnCan(const CanFrame_t *frame,uint32_t now);
void MP_GetDiagnostics(MP_Diagnostics *diagnostics,uint32_t now);
uint8_t MP_ReadyMask(uint32_t now);
void MP_Limits(uint8_t *negative,uint8_t *positive);
bool MP_Output(void *context,unsigned axis,int16_t effort);
bool MP_ChassisStill(uint32_t now);
bool MP_ChassisStoppedSince(uint32_t now,uint32_t since);
void MP_SetParallelMonitor(bool enabled);
uint8_t MP_StoppedMask(uint32_t now);
bool MP_Busy(void);
bool MP_Fault(void);
bool MP_Reset(void);
void MP_StopAll(void);
/* Explicit operator preparation: stop confirmation precedes stepper enable. */
bool MP_EnableAxis(unsigned axis,uint32_t now);
#endif

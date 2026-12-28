#ifndef MECHANISM_PARALLEL_H
#define MECHANISM_PARALLEL_H
#include "mechanism_remote.h"
typedef struct {float x1,x2,x3;} PV_Filter;
typedef struct {float from,goal;uint32_t at;} PV_Ramp;
typedef enum {PV_FAULT_NONE,PV_COMMAND_TIMEOUT,PV_LOOP_LATE,PV_NOT_READY,PV_OUTPUT_BLOCKED} PV_FaultReason;
typedef struct {
 MR_Output output;void *context;bool armed,fault,have_sequence;
 uint8_t active,phase[3],cursor,pending_stop;int16_t target[3],dispatched[3];int8_t direction[3];
 PV_Ramp step[2];PV_Filter filter[3];uint16_t sequence;uint32_t last_command,last_poll,last_dispatch;
 uint32_t blocked_at;bool blocked,paired_ramp;uint8_t attempted;
 bool linked_jog,yaw_holding; /* UBH session and current port feedback only. */
 PV_FaultReason fault_reason;uint8_t fault_axis;uint32_t fault_at;
} PV_State;
const char *PV_FaultName(PV_FaultReason);
float PV_FilterStep(PV_Filter *,float,float,float);
void PV_Init(PV_State *,MR_Output,void *);
bool PV_Arm(PV_State *,uint32_t,uint8_t);
bool PV_Command(PV_State *,uint16_t,const int16_t [3],uint32_t);
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
bool PV_ReleaseAxes(PV_State *,uint16_t,uint8_t,uint32_t);
#endif
void PV_Poll(PV_State *,uint32_t,uint8_t,uint8_t);
void PV_Stop(PV_State *,uint32_t);
bool PV_Reset(PV_State *);
#endif

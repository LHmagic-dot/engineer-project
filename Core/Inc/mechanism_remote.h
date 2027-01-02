#ifndef MECHANISM_REMOTE_H
#define MECHANISM_REMOTE_H
#include <stdbool.h>
#include "competition_arm.h"
#include <stdint.h>
#ifndef RC_YAW_HIGH_SPEED_TRIAL
#define RC_YAW_HIGH_SPEED_TRIAL 0
#endif
#ifndef RC_YAW_HIGH_SPEED_OPERATION
#define RC_YAW_HIGH_SPEED_OPERATION 0
#endif
#ifndef RC_YAW_COMMAND_MAX_EFFORT
#define RC_YAW_COMMAND_MAX_EFFORT 1000
#endif
#if RC_COMPETITION_ARM
#if RC_YAW_COMMAND_MAX_EFFORT != 15000 || !RC_YAW_HIGH_SPEED_OPERATION
#error "Competition arm requires the 15000 remote profile"
#endif
#elif RC_YAW_COMMAND_MAX_EFFORT != 1000 && RC_YAW_COMMAND_MAX_EFFORT != 5000
#error "Unsupported yaw command capability"
#endif
#if RC_YAW_COMMAND_MAX_EFFORT > 1000 && !(RC_YAW_HIGH_SPEED_TRIAL || RC_YAW_HIGH_SPEED_OPERATION)
#error "Higher yaw command capability requires the bounded high-speed profile"
#endif
#define MR_YAW_MAX_EFFORT RC_YAW_COMMAND_MAX_EFFORT

enum {MR_YAW,MR_LIFT,MR_EXTEND,MR_GRIPPER,MR_TRIM,MR_CAROUSEL,MR_AXIS_COUNT};
typedef bool (*MR_Output)(void *,unsigned,int16_t);
typedef struct {uint8_t ready_mask;uint16_t command_timeout_ms,max_jog_ms;MR_Output output;void *context;} MR_Config;
typedef enum {MR_FAULT_NONE,MR_COMMAND_TIMEOUT,MR_JOG_TIMEOUT,MR_NEGATIVE_LIMIT,
 MR_POSITIVE_LIMIT,MR_OUTPUT_FAILED,MR_STOP_OUTPUT_FAILED} MR_FaultReason;
typedef struct {
 MR_Config cfg;bool armed,fault;uint8_t active_axis;int16_t effort;
 uint32_t last_command_ms,jog_start_ms;uint16_t last_sequence;bool have_sequence,continuous;
 uint8_t stop_pending_mask;bool valid;uint32_t arm_ms;
 MR_FaultReason fault_reason;uint8_t fault_axis;uint32_t fault_at;
} MR_State;
const char *MR_FaultName(MR_FaultReason);
void MR_Init(MR_State *,MR_Config);
bool MR_Arm(MR_State *,uint32_t);
bool MR_Jog(MR_State *,uint16_t,unsigned,int16_t,uint32_t);
bool MR_Hold(MR_State *,uint16_t,unsigned,int16_t,uint32_t);
void MR_Stop(MR_State *,uint32_t);
void MR_Poll(MR_State *,uint32_t,uint8_t,uint8_t);
bool MR_Reset(MR_State *);
#endif

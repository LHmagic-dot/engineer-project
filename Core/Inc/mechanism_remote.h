#ifndef MECHANISM_REMOTE_H
#define MECHANISM_REMOTE_H
#include <stdbool.h>
#include <stdint.h>
enum {MR_YAW,MR_LIFT,MR_EXTEND,MR_GRIPPER,MR_TRIM,MR_CAROUSEL,MR_AXIS_COUNT};
typedef bool (*MR_Output)(void *,unsigned,int16_t);
typedef struct {uint8_t ready_mask;uint16_t command_timeout_ms,max_jog_ms;MR_Output output;void *context;} MR_Config;
typedef struct {
 MR_Config cfg;bool armed,fault;uint8_t active_axis;int16_t effort;
 uint32_t last_command_ms,jog_start_ms;uint16_t last_sequence;bool have_sequence,continuous;
 uint8_t stop_pending_mask;bool valid;uint32_t arm_ms;
} MR_State;
void MR_Init(MR_State *,MR_Config);
bool MR_Arm(MR_State *,uint32_t);
bool MR_Jog(MR_State *,uint16_t,unsigned,int16_t,uint32_t);
bool MR_Hold(MR_State *,uint16_t,unsigned,int16_t,uint32_t);
void MR_Stop(MR_State *,uint32_t);
void MR_Poll(MR_State *,uint32_t,uint8_t,uint8_t);
bool MR_Reset(MR_State *);
#endif

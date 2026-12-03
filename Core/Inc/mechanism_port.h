#ifndef MECHANISM_PORT_H
#define MECHANISM_PORT_H
#include "can_bridge.h"
void MP_Init(void);
void MP_Service(uint32_t now);
void MP_OnCan(const CanFrame_t *frame,uint32_t now);
uint8_t MP_ReadyMask(uint32_t now);
void MP_Limits(uint8_t *negative,uint8_t *positive);
bool MP_Output(void *context,unsigned axis,int16_t effort);
bool MP_ChassisStill(uint32_t now);
bool MP_ChassisStoppedSince(uint32_t now,uint32_t since);
bool MP_Busy(void);
bool MP_Fault(void);
bool MP_Reset(void);
void MP_StopAll(void);
/* Explicit operator preparation: stop confirmation precedes stepper enable. */
bool MP_EnableAxis(unsigned axis,uint32_t now);
#endif

#ifndef MECHANISM_APP_H
#define MECHANISM_APP_H
#include "can_bridge.h"
void Mechanism_Init(void);
void Mechanism_Service(void);
void Mechanism_Stop(void);
bool Mechanism_Command(const char *,unsigned);
bool Mechanism_AllowRaw(const CanFrame_t *);
void Mechanism_OnCan(const CanFrame_t *);
#endif

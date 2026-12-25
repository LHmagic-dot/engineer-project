#ifndef OPS_PORT_H
#define OPS_PORT_H
#include "ops.h"
void OpsPort_Init(void);
void OpsPort_NewSession(void);
bool OpsPort_DriveReady(uint32_t now);
void OpsPort_Service(void);
bool OpsPort_Get(OpsView *v);
void OpsPort_Wheel(unsigned a,unsigned rpm,uint32_t at);
void OpsPort_Print(void);
void OpsPort_Reply(uint16_t token);
#endif

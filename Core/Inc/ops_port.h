#ifndef OPS_PORT_H
#define OPS_PORT_H
#include "ops.h"
#if RC_EN1_OPS
bool EncoderPort_BindOps(void);
void Observer_Init(void);
void Observer_NewSession(void);
bool Observer_DriveReady(uint32_t now);
void Observer_Service(void);
bool Observer_Get(OpsView *v);
void Observer_Wheel(unsigned a,unsigned rpm,uint32_t at);
void Observer_Position(unsigned a,const uint8_t p[7],uint32_t at);
void Observer_Print(void);
void Observer_Reply(uint16_t token);
#endif
void OpsPort_Init(void);
void OpsPort_NewSession(void);
bool OpsPort_DriveReady(uint32_t now);
void OpsPort_Service(void);
bool OpsPort_Get(OpsView *v);
void OpsPort_Wheel(unsigned a,unsigned rpm,uint32_t at);
void OpsPort_Position(unsigned a,const uint8_t p[7],uint32_t at);
#if RC_ENCODER_MANUAL
bool EncoderPort_MayEnable(uint32_t now);
void EncoderPort_Observe(unsigned a,const uint8_t *p,unsigned n,uint32_t at);
#endif
void OpsPort_Print(void);
void OpsPort_Reply(uint16_t token);
#endif

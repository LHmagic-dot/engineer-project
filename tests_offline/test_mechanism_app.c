#define __MAIN_H
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include "mechanism_port.h"
static uint32_t clock_ms;static uint8_t ready=0x3f,negative,positive;static bool busy,faulted,still=true;
static int output_effort;static unsigned output_calls;static char reply[200];
static unsigned wheel_stops;
bool CanBridge_PriorityStopWheels(void){wheel_stops++;return true;}
uint32_t HAL_GetTick(void){return clock_ms;}
void Uart1_Puts(const char *s){snprintf(reply,sizeof reply,"%s",s);}
void MP_Init(void){} void MP_Service(uint32_t t){(void)t;}
void MP_OnCan(const CanFrame_t *f,uint32_t t){(void)f;(void)t;}
uint8_t MP_ReadyMask(uint32_t t){(void)t;return ready;}
void MP_Limits(uint8_t *n,uint8_t *p){*n=negative;*p=positive;}
bool MP_Output(void *p,unsigned a,int16_t e){(void)p;(void)a;output_effort=e;output_calls++;return true;}
bool MP_ChassisStill(uint32_t t){(void)t;return still;}
bool MP_ChassisStoppedSince(uint32_t t,uint32_t since){return still&&(uint32_t)(t-since)>=100u;}
bool MP_Busy(void){return busy;} bool MP_Fault(void){return faulted;}
bool MP_Reset(void){return !busy&&!faulted;}
void MP_StopAll(void){}
static unsigned enabled_axis;
bool MP_EnableAxis(unsigned a,uint32_t t){(void)t;enabled_axis=a;return !busy&&!faulted;}
#include "../Core/Src/mechanism_app.c"
static void command(const char *s){assert(Mechanism_Command(s,(unsigned)strlen(s)));}
int main(void){
 Mechanism_Init();assert(output_calls==0);
 command("U?");assert(strstr(reply,"ready=3F"));
 command("UE1");assert(enabled_axis==1&&!state.armed);
 still=false;command("UE2");assert(enabled_axis==1);still=true;
 ready=0;command("UA");assert(!state.armed);ready=0x3f;
 still=false;command("UA");assert(!state.armed);still=true;
 command("UA");assert(state.armed&&token==1);
 command("UJ0000000100011+00FA");assert(output_effort==250);
 CanFrame_t f={.id=0x100,.ext=1,.dlc=7,.data={0xf6,0,0,20,5,0,0x6b}};
 assert(!Mechanism_AllowRaw(&f));f.id=0x500;assert(!Mechanism_AllowRaw(&f));
 command("UJ0000000100011+00FA");assert(!state.armed&&output_effort==0);
 command("UA");assert(token==2&&state.armed);
 command("UJ0000000100021+00FA");assert(!state.armed&&output_effort==0);
 command("UA");command("UJ0000000300012-00FA");assert(output_effort==-250);
 negative=1u<<MR_EXTEND;Mechanism_Service();assert(state.fault&&!state.armed&&output_effort==0);
 assert(wheel_stops==1);
 negative=0;command("UR");assert(state.fault);clock_ms=100;command("UR");assert(!state.fault);
 f.id=0x100;assert(Mechanism_AllowRaw(&f));command("UA");assert(!state.armed);
 clock_ms=400;command("UA");assert(state.armed);
 command("US");assert(!state.armed);command("UA");command("UJ0000000500010+00FA");
 clock_ms=550;Mechanism_Service();assert(state.fault&&output_effort==0);
 f.data[2]=f.data[3]=0;assert(Mechanism_AllowRaw(&f));f.data[3]=20;assert(!Mechanism_AllowRaw(&f));
 assert(!Mechanism_Command("E",1));
 clock_ms=650;command("UR");command("UA");assert(state.armed);
 command("UE2");assert(enabled_axis==1&&!state.armed); /* Preparation cannot run during an armed session. */
 puts("PASS real mechanism protocol: ready gates, tokens, replay, limits, wheel interlock, timeout");
 return 0;
}

#define __MAIN_H
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
#include "mechanism_port.h"
static uint32_t clock_ms;static uint8_t ready=0x3f,negative,positive;static bool busy,faulted,still=true;
static int output_effort;static unsigned output_calls;static char reply[512];
static unsigned wheel_stops,pid_calls,last_ki,calibration_calls,mode_calls,rigidity_calls,extend_pid_calls;static bool pid_submit=true;
bool CanBridge_SetWheelKi(uint8_t ki){pid_calls++;last_ki=ki;return pid_submit;}
bool CanBridge_SetWheelPidPreset(uint8_t preset){pid_calls++;last_ki=preset;return pid_submit;}
bool CanBridge_SaveWheelPidPreset5(void){pid_calls++;last_ki=0x85;return pid_submit;}
bool CanBridge_PriorityStopWheels(void){wheel_stops++;return true;}
uint32_t HAL_GetTick(void){return clock_ms;}
void Uart1_Puts(const char *s){snprintf(reply,sizeof reply,"%s",s);}
void MP_Init(void){} void MP_Service(uint32_t t){(void)t;}
void MP_OnCan(const CanFrame_t *f,uint32_t t){(void)f;(void)t;}
uint8_t MP_ReadyMask(uint32_t t){(void)t;return ready;}
void MP_Limits(uint8_t *n,uint8_t *p){*n=negative;*p=positive;}
bool MP_Output(void *p,unsigned a,int16_t e){(void)p;(void)a;output_effort=e;output_calls++;return true;}
MP_ChassisIssue MP_LastChassisIssue(void){return (MP_ChassisIssue){0};}
static bool linked_can;
bool MP_ChassisLinked(uint32_t t){(void)t;return linked_can;}
bool MP_ChassisStill(uint32_t t){(void)t;return still;}
bool MP_ChassisStoppedSince(uint32_t t,uint32_t since){return still&&(uint32_t)(t-since)>=100u;}
bool MP_VerifyYawStopped(uint32_t now){(void)now;return false;}
bool MP_SetExtendMode(bool c,uint32_t now){(void)c;(void)now;mode_calls++;return false;}
bool MP_SetExtendRigidity(uint16_t c,uint32_t now){(void)c;(void)now;rigidity_calls++;return false;}
unsigned MP_GetModeWriteState(void){return 0;}
unsigned MP_GetMotorInfoSize(void){return 0;}
bool MP_SetExtendKi(uint8_t ki,uint32_t now){(void)ki;(void)now;extend_pid_calls++;return false;}
unsigned MP_GetPidReject(void){return 0;}
bool MP_GetPidWriteAck(void){return false;}
bool MP_QueryMotorInfo(unsigned a,unsigned c,uint32_t now){(void)a;(void)c;(void)now;return false;}
bool MP_GetMotorInfo(unsigned *a,unsigned *c,uint8_t bytes[5],uint32_t *at){*a=*c=0;*at=0;memset(bytes,0,5);return false;}
bool MP_StartCalibration(uint32_t now){(void)now;calibration_calls++;return true;}
void MP_GetCalibration(MP_CalibrationStatus *d,uint32_t now){(void)now;memset(d,0,sizeof *d);}
bool MP_QuerySystem(unsigned a,uint32_t now){(void)a;(void)now;return false;}
bool MP_GetSystem(unsigned *a,uint8_t bytes[35],uint32_t *at){*a=0;*at=0;memset(bytes,0,35);return false;}
bool MP_QueryConfig(unsigned a,uint32_t now){(void)a;(void)now;return false;}
bool MP_GetConfig(unsigned *a,uint8_t bytes[35],uint32_t *at){*a=0;*at=0;memset(bytes,0,35);return false;}
bool MP_QueryPid(unsigned axis,uint32_t now){(void)axis;(void)now;return false;}
bool MP_GetPid(unsigned *axis,uint32_t v[4],uint32_t *at){*axis=0;memset(v,0,16);*at=0;return false;}
void MP_SetParallelMonitor(bool enabled){(void)enabled;}
void MP_SetJogLease(bool allow,uint32_t now){(void)allow;(void)now;}
bool MP_JogHolding(void){return false;}
static uint8_t stopped_mask=7;
uint8_t MP_StoppedMask(uint32_t now){(void)now;return stopped_mask;}
bool MP_ColdReadClosing(void){return false;}
bool MP_Busy(void){return busy;} bool MP_Fault(void){return faulted;}
static unsigned hard_resets;
static bool parked;
bool MP_CanKeepPreparation(uint32_t t,uint32_t since){return parked&&!busy&&!faulted&&MP_ChassisStoppedSince(t,since);}
bool MP_Reset(void){hard_resets++;return !busy&&!faulted;}
void MP_StopAll(void){}
void MP_EmergencyStop(uint32_t now){(void)now;faulted=true;}
static unsigned trace_reads;
bool MP_GetYawTraceInfo(MP_YawTraceInfo *d){trace_reads++;if(busy)return false;*d=(MP_YawTraceInfo){.session=2,.total=70,.trigger_at=1234,.count=64,.triggered=1,.trigger_index=43,.frozen=1,.reason=MP_YAW_TRACE_POST_DONE};return true;}
bool MP_GetYawTraceEntry(unsigned i,MP_YawTraceEntry *d){if(busy||i>=64)return false;*d=(MP_YawTraceEntry){.at=1234+i,.tx_at=1230,.position_urad=-1234567,.velocity_urad_s=156000,.torque_unm=-144000,.target_urad=-1237567,.command_urad_s=92000,.tx={0,1,2,3,0xfc,0xfd,0xfe,0xff},.tx_valid=1,.status=1,.tx_id=0x101};return true;}
bool MP_QueryYawReadback(uint8_t r,uint32_t now){(void)r;(void)now;return false;}
bool MP_GetYawReadback(uint8_t *r,uint32_t *raw,uint32_t *at,uint32_t now){(void)now;*r=0;*raw=*at=0;return false;}
uint32_t MP_YawRequiredTrialRun(void){
#if RC_YAW_HIGH_SPEED_TRIAL
 return 625;
#else
 return 0;
#endif
}
uint8_t MP_YawControlMode(void){return 2;}
uint32_t MP_YawTrialLimit(void){return 1800;}
static unsigned trial_calls,trial_run,trial_pending;
uint32_t MP_YawTrialPendingMs(uint32_t now){(void)now;return !busy&&!faulted&&still?trial_pending:0;}
bool MP_YawTrialIntentValid(uint32_t run){return trial_pending==run&&run!=0;}
bool MP_SetYawTrial(uint32_t run,uint32_t now){(void)now;trial_calls++;trial_run=run;if(!busy&&!faulted&&still){trial_pending=run;return true;}return false;}
bool MP_SetYawPointTrial(float delta,uint32_t now){(void)delta;(void)now;return false;}
bool MP_SetYawPointHold(float delta,uint32_t now){(void)delta;(void)now;return false;}
void MP_GetYawPointStatus(MP_YawPointStatus *s,uint32_t now){(void)now;memset(s,0,sizeof(*s));}
static unsigned diagnostics_calls;
void MP_GetDiagnostics(MP_Diagnostics *d,uint32_t t){
 (void)t;diagnostics_calls++;memset(d,0,sizeof(*d));
 d->port_fault=faulted?1u:0u;
 d->speed_valid=1u;d->speed_rpm10[0]=-37;d->speed_at[0]=1234u;
 d->pos_valid=2u;d->pos_mag[1]=9876543u;d->pos_negative[1]=1u;d->pos_at[1]=4321u;
 d->yaw_state=7u;d->yaw_fault=2u;d->yaw_have_feedback=1u;
 d->yaw_position_mrad=-1234;d->yaw_velocity_mrad_s=567;d->yaw_torque_mnm=-89;
 d->yaw_last_rx=777u;
}
static unsigned enabled_axis;
bool MP_EnableAxis(unsigned a,uint32_t t){(void)t;enabled_axis=a;return !busy&&!faulted;}
#include "../Core/Src/mechanism_app.c"
static void command(const char *s){assert(Mechanism_Command(s,(unsigned)strlen(s)));}
/* X42S volatile communication timeout: 68 38 00 00 00 01 F4 6B (500 ms, save flag 0). */
static CanFrame_t heartbeat(unsigned addr){
 CanFrame_t f={.id=addr<<8,.ext=1,.dlc=8,.data={0x68,0x38,0x00,0x00,0x00,0x01,0xF4,0x6B}};
 return f;
}
int main(void){
 Mechanism_Init();assert(output_calls==0);
 command("UY?");assert(strncmp(reply,"UY,ok=1,",8)==0);
 assert(strstr(reply,"session=2,count=64,total=70")&&strstr(reply,"trigger=1,ti=43,tt=1234,post=0,frozen=1,reason=1"));
 {unsigned outs=output_calls,stops=wheel_stops;command("UY00");assert(strstr(reply,"i=00,t=1234,p=-1234567,v=156000,tau=-144000,ref=-1237567,cmd=92000")&&strstr(reply,"id=101,tx=00010203FCFDFEFF"));
  command("UY3F");assert(strstr(reply,"i=3F,t=1297"));command("UY40");assert(strstr(reply,"UY,ok=0,reason=RANGE"));
  command("UY0g");assert(strstr(reply,"UY,ok=0,reason=COMMAND"));
  unsigned reads=trace_reads;busy=true;command("UY?");assert(strstr(reply,"UY,ok=0,reason=RUNNING"));busy=false;
  state.armed=true;command("UY00");assert(strstr(reply,"UY,ok=0,reason=RUNNING")&&state.armed);state.armed=false;
  parallel.armed=true;command("UY?");assert(strstr(reply,"UY,ok=0,reason=RUNNING")&&parallel.armed);parallel.armed=false;
  assert(output_calls==outs&&wheel_stops==stops&&trace_reads==reads+1);
 }
 command("UF?");assert(strstr(reply,"UF,source=NONE,reason=NONE,axis=255,at=0"));
 /* Heartbeat-only timeout configuration is accepted read-like on all four wheels while idle. */
 for(unsigned addr=1;addr<=4;addr++){CanFrame_t h=heartbeat(addr);assert(Mechanism_AllowRaw(&h));}
 {CanFrame_t h=heartbeat(1);h.dlc=7;assert(!Mechanism_AllowRaw(&h));} /* wrong size */
 {CanFrame_t h=heartbeat(1);h.data[7]=0x6A;assert(!Mechanism_AllowRaw(&h));} /* bad checksum */
 {CanFrame_t h=heartbeat(1);h.data[2]=1;assert(!Mechanism_AllowRaw(&h));} /* save to flash */
 {CanFrame_t h=heartbeat(1);h.data[5]=0;h.data[6]=0;assert(!Mechanism_AllowRaw(&h));} /* disable (0 ms) */
 {CanFrame_t h=heartbeat(1);h.data[6]=0xF5;assert(!Mechanism_AllowRaw(&h));} /* 501 ms */
 {CanFrame_t h=heartbeat(1);h.data[3]=1;assert(!Mechanism_AllowRaw(&h));} /* other timeout bytes */
 {CanFrame_t h=heartbeat(1);h.data[0]=0x69;assert(!Mechanism_AllowRaw(&h));} /* other command */
 {CanFrame_t h=heartbeat(1);h.id=0x500;assert(!Mechanism_AllowRaw(&h));} /* other address */
 {CanFrame_t h=heartbeat(1);h.id=0x000;assert(!Mechanism_AllowRaw(&h));}
 {CanFrame_t h=heartbeat(1);h.id=0x101;assert(!Mechanism_AllowRaw(&h));}
 {CanFrame_t h=heartbeat(1);h.rtr=1;assert(!Mechanism_AllowRaw(&h));} /* remote frame */
 {CanFrame_t h=heartbeat(1);h.ext=0;assert(!Mechanism_AllowRaw(&h));} /* standard frame */
 assert(output_calls==0&&wheel_stops==0); /* read-like: never initiates motion */
 /* Manual V1.0.5 p67/68/83/84 read-only queries: 1F version, 21 Emm PID, 24 bus voltage. */
 {
  static const uint8_t opcodes[]={0x1F,0x21,0x24}; /* 3 codes */
  for(unsigned i=0;i<sizeof opcodes/sizeof opcodes[0];i++)for(unsigned addr=1;addr<=4;addr++){ /* x 4 wheels */
   CanFrame_t q={.id=addr<<8,.ext=1,.dlc=2,.data={opcodes[i],0x6B}};
   assert(Mechanism_AllowRaw(&q));
   {CanFrame_t b=q;b.data[1]=0x6A;assert(!Mechanism_AllowRaw(&b));} /* malformed checksum */
   {CanFrame_t b=q;b.dlc=1;assert(!Mechanism_AllowRaw(&b));}      /* dlc too short */
   {CanFrame_t b=q;b.dlc=3;assert(!Mechanism_AllowRaw(&b));}      /* dlc too long */
   {CanFrame_t b=q;b.id=0x500;assert(!Mechanism_AllowRaw(&b));}   /* address gate */
   {CanFrame_t b=q;b.rtr=1;assert(!Mechanism_AllowRaw(&b));}      /* remote frame */
   {CanFrame_t b=q;b.ext=0;assert(!Mechanism_AllowRaw(&b));}      /* standard frame */
  }
 }
 /* With the mechanism armed, a read must not grant a control frame. */
 {
  const CanFrame_t queries[]={
   {.ext=1,.dlc=2,.data={0x27,0x6b}}, {.ext=1,.dlc=2,.data={0x33,0x6b}},
   {.ext=1,.dlc=3,.data={0x42,0x6c,0x6b}}, {.ext=1,.dlc=3,.data={0x43,0x7a,0x6b}}
  };
  state.armed=true;
  for(unsigned addr=1;addr<=4;addr++){
   for(unsigned i=0;i<sizeof queries/sizeof queries[0];i++){
    CanFrame_t q=queries[i];q.id=addr<<8;
    assert(Mechanism_AllowRaw(&q));
    for(unsigned dlc=0;dlc<=8;dlc++){
     CanFrame_t b=q;b.dlc=dlc;
     assert(Mechanism_AllowRaw(&b)==(dlc==q.dlc));
    }
    for(unsigned j=1;j<q.dlc;j++){
     CanFrame_t b=q;
     for(unsigned v=0;v<256;v++){
      b.data[j]=(uint8_t)v;
      assert(Mechanism_AllowRaw(&b)==(v==q.data[j]));
     }
    }
    CanFrame_t b=q;b.rtr=1;assert(!Mechanism_AllowRaw(&b));
    b=q;b.ext=0;assert(!Mechanism_AllowRaw(&b));
    b=q;b.id++;assert(!Mechanism_AllowRaw(&b));
    b=q;b.id=0x500;assert(!Mechanism_AllowRaw(&b));
   }
   CanFrame_t enable={.id=addr<<8,.ext=1,.dlc=5,.data={0xf3,0xab,1,0,0x6b}};
   CanFrame_t speed={.id=addr<<8,.ext=1,.dlc=7,.data={0xf6,0,0,1,10,0,0x6b}};
   assert(!Mechanism_AllowRaw(&enable)&&!Mechanism_AllowRaw(&speed));
  }
  state.armed=false;
  CanFrame_t write={.id=0x200,.ext=1,.dlc=8,.data={0x48,0xd1,1,0,0,0,0,0x6b}};
  assert(!Mechanism_AllowRaw(&write));
  write.data[0]=0x4a;write.data[1]=0xc3;assert(!Mechanism_AllowRaw(&write));
  write.data[0]=0xfd;assert(!Mechanism_AllowRaw(&write));
  write.dlc=2;write.data[0]=0x26;write.data[1]=0x6b;assert(!Mechanism_AllowRaw(&write));
 }
 assert(output_calls==0&&wheel_stops==0); /* queries stay read-like */
 command("U?");assert(strstr(reply,"ready=3F"));
 /* UT is a distinct diagnostics view; the U? schema and state machine stay unchanged. */
 command("UT");assert(strncmp(reply,"UT,",3)==0);
 assert(strstr(reply,"pf=0")&&strstr(reply,"cf=0")&&strstr(reply,"sv=01")&&strstr(reply,"s0=-37"));
 assert(strstr(reply,"ys=7")&&strstr(reply,"yp=-1234")&&strstr(reply,"yrx=777"));
 assert(diagnostics_calls==1&&output_calls==0&&wheel_stops==0&&!state.armed);
 command("UN?");assert(strstr(reply,"UN,mode=0,verified=0")&&strstr(reply,"gr=00000000"));
 assert(output_calls==0&&wheel_stops==0&&!state.armed);
 command("UW00FA");assert(strstr(reply,"UW,ok=1,run=250,limit=1800")&&trial_calls==1&&trial_run==250);
 command("UW01F4");assert(strstr(reply,"UW,ok=1,run=500")&&trial_calls==2&&trial_run==500);
 command("UW0001");assert(strstr(reply,"UW,ok=0")&&trial_calls==2);
 /* Losing staged RAM before trial-arm must not fall back to ordinary motion. */
 trial_pending=0;command("UAW");assert(strstr(reply,"ok=0")&&!state.armed);

 assert(output_calls==0&&wheel_stops==0&&!state.armed);
 command("UNR19");assert(strstr(reply,"UNR,ok=0,valid=0"));
 command("UNR?");assert(strstr(reply,"UNR,ok=1,valid=0"));
 assert(output_calls==0&&wheel_stops==0&&!state.armed);
 /* The completed one-shot calibration must not be exposed after an MCU reset. */
 command("UZ2");assert(calibration_calls==0&&strstr(reply,"ok=0"));
 const char *temporary_writes[]={"UF2","UGL","UGB","UQ2H","UQ2B","UQ2P","UQ2F","UQ2N"};
 for(unsigned i=0;i<sizeof temporary_writes/sizeof temporary_writes[0];i++){
  command(temporary_writes[i]);assert(strstr(reply,"ok=0"));
 }
 assert(mode_calls==0&&rigidity_calls==0&&extend_pid_calls==0);
 command("UO2");assert(mode_calls==1); /* Exact RAM-only preparation remains available. */
 command("U?");assert(strncmp(reply,"U,",2)==0&&strstr(reply,"ready=3F"));
 /* Restricted volatile Ki experiment: exact commands, idle gates and submission result. */
 command("UK10");assert(pid_calls==1&&last_ki==10&&strstr(reply,"ok=1"));
 command("UK20");assert(pid_calls==2&&last_ki==20);
 command("UK11");command("UK100");assert(pid_calls==2&&strstr(reply,"ok=0"));
 still=false;command("UK10");assert(pid_calls==2);still=true;
 busy=true;command("UK10");assert(pid_calls==2);busy=false;
 faulted=true;command("UK10");assert(pid_calls==2);faulted=false;
 pid_submit=false;command("UK10");assert(pid_calls==3&&strstr(reply,"ok=0"));pid_submit=true;
 command("UP2");assert(pid_calls==4&&last_ki==2&&strstr(reply,"ok=1"));
 command("UP3");assert(pid_calls==5&&last_ki==3);
 command("UP4");assert(pid_calls==6&&last_ki==4);
 command("UP5");assert(pid_calls==7&&last_ki==5);
 command("UP6");assert(pid_calls==7&&strstr(reply,"ok=0"));
 command("UP5S");assert(pid_calls==8&&last_ki==0x85);
 command("UP4S");command("UP5SS");assert(pid_calls==8&&strstr(reply,"ok=0"));
 still=false;command("UP5S");assert(pid_calls==8);still=true;
 busy=true;command("UP5S");assert(pid_calls==8);busy=false;
 faulted=true;command("UP5S");assert(pid_calls==8);faulted=false;
 command("UR"); /* Clear diagnostics from the deliberately injected idle port faults. */
 command("UE1");assert(enabled_axis==1&&!state.armed);
 still=false;command("UE2");assert(enabled_axis==1);still=true;
 ready=0;command("UA");assert(!state.armed);ready=0x3f;
 still=false;command("UA");assert(!state.armed);still=true;
 command("UA");assert(state.armed&&token==1);
 {unsigned calls=pid_calls;assert(state.armed);command("UP5S");assert(pid_calls==calls&&!state.armed);state.armed=true;command("UK10");assert(pid_calls==calls&&!state.armed);state.armed=true;}
 /* Diagnostics are read-only and must not disturb an armed session. */
 {unsigned outs=output_calls;command("UT");assert(strncmp(reply,"UT,",3)==0);
  assert(diagnostics_calls==3&&state.armed&&output_calls==outs&&wheel_stops==0);
  command("UF?");assert(strncmp(reply,"UF,",3)==0&&state.armed&&output_calls==outs&&wheel_stops==0);}
 {unsigned trials=trial_calls,outs=output_calls;command("UW00FA");
  assert(strstr(reply,"UW,ok=0")&&trial_calls==trials&&state.armed&&output_calls==outs);}
 command("UJ0000000100011+00FA");assert(output_effort==250);
 CanFrame_t f={.id=0x100,.ext=1,.dlc=7,.data={0xf6,0,0,20,5,0,0x6b}};
 assert(!Mechanism_AllowRaw(&f));f.id=0x500;assert(!Mechanism_AllowRaw(&f));
 command("UJ0000000100011+00FA");assert(!state.armed&&output_effort==0);
 command("UA");assert(token==2&&state.armed);
 command("UJ0000000100021+00FA");assert(!state.armed&&output_effort==0);
 command("UA");command("UJ0000000300012-00FA");assert(output_effort==-250);
 negative=1u<<MR_EXTEND;Mechanism_Service();assert(state.fault&&!state.armed&&output_effort==0);
 command("UF?");assert(strstr(reply,"source=MR,reason=NEGATIVE_LIMIT,axis=2,at=0"));
 faulted=true;clock_ms=1;command("UF?");assert(strstr(reply,"reason=NEGATIVE_LIMIT,axis=2,at=0"));faulted=false;clock_ms=0;
 assert(wheel_stops==1);
 parked=true;unsigned n_hard=hard_resets;
 negative=0;command("UR");assert(state.fault);clock_ms=100;command("UR");assert(!state.fault);
 assert(hard_resets==n_hard+1); /* A limit always takes the full reset path. */
 command("UF?");assert(strstr(reply,"source=NONE,reason=NONE,axis=255,at=0"));
 f.id=0x100;assert(Mechanism_AllowRaw(&f));command("UA");assert(!state.armed);
 clock_ms=400;command("UA");assert(state.armed);
 command("US");assert(!state.armed);command("UA");command("UJ0000000500010+00FA");
 clock_ms=550;Mechanism_Service();assert(state.fault&&output_effort==0);
 f.data[2]=f.data[3]=0;assert(Mechanism_AllowRaw(&f));f.data[3]=20;assert(!Mechanism_AllowRaw(&f));
 assert(!Mechanism_Command("E",1));
 clock_ms=650;n_hard=hard_resets;command("UR");
 assert(!state.fault&&!state.armed&&!parallel.armed&&hard_resets==n_hard);
 command("UA");assert(state.armed);parked=false;
 command("UE2");assert(enabled_axis==1&&!state.armed); /* Preparation cannot run during an armed session. */
 /* Timeout configuration stays read-like during armed and faulted states. */
 command("UA");assert(state.armed);{CanFrame_t h=heartbeat(1);assert(Mechanism_AllowRaw(&h));}
 assert(!Mechanism_AllowRaw(&f)); /* existing nonzero-speed interlock unchanged */
 {char jog[32];(void)snprintf(jog,sizeof jog,"UJ%08lX00012-00FA",(unsigned long)token);command(jog);}
 negative=1u<<MR_EXTEND;Mechanism_Service();assert(state.fault&&!state.armed);
 {CanFrame_t h=heartbeat(4);assert(Mechanism_AllowRaw(&h));}
 negative=0;
 /* Continuous capability and wire command share all existing interlocks. */
 clock_ms+=1000;negative=positive=0;command("UR");command("U?");assert(strstr(reply,"hold=07"));
 for(unsigned axis=0;axis<3;axis++){
  command("UA");assert(state.armed);
  for(unsigned i=0;i<=250;i++){
   char h[32];snprintf(h,sizeof h,"UH%08lX%04X%X+00FA",(unsigned long)token,i+1,axis);
   command(h);assert(state.armed&&output_effort==250);clock_ms+=40;
  }
  command("US");assert(!state.armed&&output_effort==0);
 }
 command("UA");{char h[32];snprintf(h,sizeof h,"UH%08lX00013+00FA",(unsigned long)token);command(h);assert(!state.armed);}
 command("UA");{char h[32];snprintf(h,sizeof h,"UH%08lX00011+00FA",(unsigned long)token);command(h);assert(state.armed);
 snprintf(h,sizeof h,"UH%08lX00021-00FA",(unsigned long)token);command(h);assert(!state.armed&&output_effort==0);}
 /* UB/UV owns a separate simultaneous session; legacy commands cannot take over. */
 clock_ms+=1000;command("US");command("UR");command("UB");assert(parallel.armed&&!state.armed);
 for(unsigned i=0;i<250;i++){
  char v[40];snprintf(v,sizeof v,"UV%08lX%04X+00FA+00FA-00FA",(unsigned long)token,i+1);
  command(v);assert(parallel.armed&&!parallel.fault);
  for(unsigned tick=0;tick<4;tick++){clock_ms+=10;Mechanism_Service();}
 }
 assert(parallel.active==7);command("U?");assert(strstr(reply,"vec=07")&&strstr(reply,"va=1"));
 {char v[40];snprintf(v,sizeof v,"UV%08lX%04X+00FA+0000-00FA",(unsigned long)token,251);command(v);}
 assert(parallel.target[0]==250&&parallel.target[1]==0&&parallel.target[2]==-250);
 {char v[40];snprintf(v,sizeof v,"UV%08lX%04X+00FA+0000-00FA",(unsigned long)token,251);command(v);}
 assert(!parallel.armed); /* replay disarms every parallel axis */
 clock_ms+=1000;command("UB");assert(parallel.armed);command("UA");assert(!parallel.armed&&!state.armed);
 command("UB");assert(parallel.armed);still=false;Mechanism_Service();assert(!parallel.armed&&state.fault);still=true;
 command("UF?");assert(strstr(reply,"source=APP,reason=CHASSIS_FEEDBACK,axis=255"));
 clock_ms+=1000;command("UR");command("UF?");assert(strstr(reply,"source=NONE,reason=NONE"));
 /* Yaw alone accepts the new 0.1rad/s request; stepper limits remain unchanged. */
 command("UB");assert(parallel.armed);
 {char v[40];snprintf(v,sizeof v,"UV%08lX0001+03E8+00FA-00FA",(unsigned long)token);command(v);
  assert(parallel.armed&&parallel.target[0]==1000&&parallel.target[1]==250&&parallel.target[2]==-250);
  snprintf(v,sizeof v,"UV%08lX0002-03E8+00FA-00FA",(unsigned long)token);command(v);assert(parallel.target[0]==-1000);
  snprintf(v,sizeof v,"UV%08lX0003+03E9+00FA-00FA",(unsigned long)token);command(v);assert(!parallel.armed&&strstr(reply,"ok=0"));
  command("UB");snprintf(v,sizeof v,"UV%08lX0001-03E9+0000+0000",(unsigned long)token);command(v);assert(!parallel.armed&&strstr(reply,"ok=0"));
  command("UB");snprintf(v,sizeof v,"UV%08lX0001+00FA+00FB+0000",(unsigned long)token);command(v);assert(!parallel.armed&&strstr(reply,"ok=0"));}
 command("UB");assert(parallel.armed);faulted=true;Mechanism_Service();
 command("UF?");assert(strstr(reply,"source=APP,reason=PORT_FAULT"));faulted=false;
 clock_ms+=1000;command("UR");command("UB");assert(parallel.armed);
 {char v[40];snprintf(v,sizeof v,"UV%08lX0001+00FA+0000+0000",(unsigned long)token);command(v);}
 clock_ms+=10;Mechanism_Service();ready&=(uint8_t)~1u;clock_ms+=10;Mechanism_Service();
 command("UF?");assert(strstr(reply,"source=PV,reason=NOT_READY,axis=0"));ready=0x3f;
 clock_ms+=1000;command("UR");command("UA");assert(state.armed);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00011+00FA",(unsigned long)token);command(h);}
 ready&=(uint8_t)~2u;clock_ms+=10;Mechanism_Service();
 command("UF?");assert(strstr(reply,"source=APP,reason=NOT_READY,axis=1"));ready=0x3f;
 clock_ms+=1000;command("UR");command("UB");assert(parallel.armed);
 {char v[40];snprintf(v,sizeof v,"UV%08lX0001+0000-00FA+0000",(unsigned long)token);command(v);}
 clock_ms+=10;Mechanism_Service();negative=2u;clock_ms+=10;Mechanism_Service();
 command("UF?");assert(strstr(reply,"source=APP,reason=NEGATIVE_LIMIT,axis=1"));negative=0;
 clock_ms+=1000;command("UR");command("UW00FA");
 command("UA");assert(!state.armed&&strstr(reply,"ok=0"));
 command("UAW");assert(state.armed);
 {unsigned outs=output_calls;char h[32];trial_pending=0;
  snprintf(h,sizeof h,"UH%08lX00010+00FA",(unsigned long)token);command(h);
  assert(!state.armed&&strstr(reply,"ok=0")&&output_calls==outs);}
 command("UW00FA");command("UAW");assert(state.armed);
 {unsigned outs=output_calls;char h[32];
  snprintf(h,sizeof h,"UH%08lX00011+00FA",(unsigned long)token);command(h);
  assert(!state.armed&&strstr(reply,"ok=0")&&output_calls==outs);}
 trial_pending=0;
 clock_ms+=1000;command("UR");command("UAC");assert(state.armed&&compact_acks);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010+00FA",(unsigned long)token);command(h);assert(!strncmp(reply,"UK,H,",5));}
 command("US");assert(!compact_acks);command("UBC");assert(parallel.armed&&compact_acks);
 {char v[40];snprintf(v,sizeof v,"UV%08lX0001+00FA+0000+0000",(unsigned long)token);command(v);assert(!strncmp(reply,"UK,V,",5));
  command(v);assert(!parallel.armed&&!strncmp(reply,"U,ok=0",6));}
 puts("PASS real mechanism protocol: ready gates, tokens, replay, limits, wheel interlock, timeout");
 return 0;
}

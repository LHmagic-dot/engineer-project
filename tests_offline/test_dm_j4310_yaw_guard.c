#include "dm_j4310_yaw_guard.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef RC_YAW_NATIVE_KI_TUNING
#define RC_YAW_NATIVE_KI_TUNING 0
#endif
#ifndef RC_YAW_NATIVE_KI_ASR
#define RC_YAW_NATIVE_KI_ASR .001f
#endif
#ifndef RC_YAW_NATIVE_KP_TUNING
#define RC_YAW_NATIVE_KP_TUNING 0
#endif
#ifndef RC_YAW_NATIVE_KP_ASR
#define RC_YAW_NATIVE_KP_ASR .00744f
#endif
#ifndef RC_YAW_NATIVE_SPEED_SERVO
#define RC_YAW_NATIVE_SPEED_SERVO 0
#endif
#define EXPECTED_NATIVE_MODE (RC_YAW_NATIVE_SPEED_SERVO?3:2)
#ifndef RC_YAW_NATIVE_BW_TUNING
#define RC_YAW_NATIVE_BW_TUNING 0
#endif
#ifndef RC_YAW_NATIVE_BW_HZ
#define RC_YAW_NATIVE_BW_HZ 80.0f
#endif
static unsigned checks,failures;
#define CHECK(x) do{checks++;if(!(x)){failures++;printf("FAIL %d: %s\n",__LINE__,#x);}}while(0)
static uint32_t bits(float f){uint32_t u;memcpy(&u,&f,4);return u;}
static float value(uint32_t u){float f;memcpy(&f,&u,4);return f;}
static uint32_t le(const uint8_t *p){return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static unsigned enc(float x,float max,unsigned n){return (unsigned)lroundf((x+max)*((1u<<n)-1)/(2*max));}
typedef struct {
 DM_Frame frame[4096];uint32_t due[4096],sent_at[4096];bool cancelled_frame[4096];unsigned head,tail;
 uint32_t clock,mode,timeout;float gr,uv,bus,pmax,vmax,tmax,oc,acc,dec,maxspeed;
 float speedkp,speedki,poskp,poski,damping,bw,position,velocity,goal,relax;
 unsigned enables,disables,writes,position_frames;bool enabled,primed,cancelled,mode_written,ki_written,kp_written,bw_written,drop_feedback,fail;
 uint8_t drop_ack,wrong_ack,bad_readback;
} Motor;
static bool special(const DM_Frame *f){if(f->len!=8)return false;for(unsigned i=0;i<7;i++)if(f->data[i]!=255)return false;return true;}
static bool send(void *ctx,const DM_Frame *f){
 Motor *b=ctx;if(b->fail||b->tail>=4096)return false;
 CHECK(f->id<=0x7ff&&(f->len==4||f->len==8));
 if(f->id==0x7ff){CHECK(f->data[2]==0x33||f->data[2]==0x55);if(f->data[2]==0x55){
  CHECK(!b->cancelled);CHECK(f->data[3]==0x16||f->data[3]==3||f->data[3]==9||f->data[3]==4||f->data[3]==5||f->data[3]==6||f->data[3]==0x0a||(RC_YAW_NATIVE_KI_TUNING&&f->data[3]==0x1a)||(RC_YAW_NATIVE_KP_TUNING&&f->data[3]==0x19)||(RC_YAW_NATIVE_BW_TUNING&&f->data[3]==0x20));
 }}else if(special(f)){
  CHECK(f->data[7]==0xfc||f->data[7]==0xfd);
  if(f->data[7]==0xfc)CHECK(!b->cancelled);
  if(f->data[7]==0xfd){ /* Same ownership preemption as the deployed adapter. */
   for(unsigned i=b->head;i<b->tail;i++)if(!b->cancelled_frame[i]&&special(&b->frame[i])&&b->frame[i].data[7]==0xfd)CHECK(b->sent_at[i]!=b->clock);
   for(unsigned i=b->head;i<b->tail;i++)b->cancelled_frame[i]=true;
  }
 }else CHECK(f->id==DM_ControlId(1,EXPECTED_NATIVE_MODE)&&f->len==(RC_YAW_NATIVE_SPEED_SERVO?4:8)); /* No ordinary MIT control may escape. */
 b->frame[b->tail]=*f;b->due[b->tail]=b->clock+1u;b->sent_at[b->tail]=b->clock;b->tail++;return true;
}
static void setup(DM_Controller *m,Motor *b,unsigned mode){
 memset(b,0,sizeof *b);b->mode=mode;b->gr=10;b->uv=15;b->bus=24;b->pmax=12.5f;b->vmax=30;b->tmax=10;b->oc=.8f;
 b->acc=.1f;b->dec=-.1f;b->maxspeed=100;b->speedkp=.00372f;b->speedki=.002f;b->poskp=10;b->poski=0;b->damping=2;b->bw=20;b->position=1.0003f;
 DM_Init(m,(DM_Config){1,0,.1f,10,1,.1f,true},send,b);
}
static DM_Frame feedback(const DM_Controller *m,float p,float v,float torque,unsigned status){
 unsigned pi=enc(p,m->limits.pmax,16),vi=enc(v,m->limits.vmax,12),ti=enc(torque,m->limits.tmax,12);
 DM_Frame f={.id=m->config.master_id,.len=8,.data={(uint8_t)((status<<4)|m->config.motor_id),(uint8_t)(pi>>8),(uint8_t)pi,(uint8_t)(vi>>4),(uint8_t)((vi<<4)|(ti>>8)),(uint8_t)ti,30,30}};return f;
}
static uint32_t readreg(Motor *b,unsigned r){switch(r){
 case 0x0a:return b->mode;case 0x14:return bits(b->gr);case 0:return bits(b->uv);case 0x3c:return bits(b->bus);
 case 0x15:return bits(b->pmax);case 0x16:return bits(b->vmax);case 0x17:return bits(b->tmax);case 3:return bits(b->oc);case 9:return b->timeout;
 case 0x19:return bits(b->speedkp);case 0x1a:return bits(b->speedki);case 0x1b:return bits(b->poskp);case 0x1c:return bits(b->poski);
 case 0x1f:return bits(b->damping);case 0x20:return bits(b->bw);case 4:return bits(b->acc);case 5:return bits(b->dec);case 6:return bits(b->maxspeed);
 default:CHECK(false);return 0;}}
static void write_reg(Motor *b,unsigned r,uint32_t u){CHECK(!b->enabled);b->writes++;switch(r){
 case 0x16:b->vmax=value(u);CHECK(b->vmax==1);break;case 3:b->oc=value(u);CHECK(b->oc<=.100001f);break;
 case 9:b->timeout=u;CHECK(u==2000);break;case 4:b->acc=value(u);CHECK(b->acc<=DM_NATIVE_ACCEL_SETTING+.000001f&&b->acc>0);break;
 case 5:b->dec=value(u);CHECK(b->dec>=-DM_NATIVE_ACCEL_SETTING-.000001f&&b->dec<0);break;case 6:b->maxspeed=value(u);CHECK(b->maxspeed<=DM_NATIVE_MAX_SPEED_SETTING+.000001f);break;
 case 0x20:CHECK(RC_YAW_NATIVE_BW_TUNING);b->bw_written=true;b->bw=value(u);CHECK(b->bw==(float)RC_YAW_NATIVE_BW_HZ);break;
 case 0x19:CHECK(RC_YAW_NATIVE_KP_TUNING);b->kp_written=true;b->speedkp=value(u);CHECK(b->speedkp==(float)RC_YAW_NATIVE_KP_ASR);break;
 case 0x1a:CHECK(RC_YAW_NATIVE_KI_TUNING);b->ki_written=true;b->speedki=value(u);CHECK(b->speedki==(float)RC_YAW_NATIVE_KI_ASR);break;
 case 0x0a:CHECK(u==EXPECTED_NATIVE_MODE);b->mode=u;b->mode_written=true;b->primed=false;b->goal=0;break;default:CHECK(false);break;}}
static void pump(DM_Controller *m,Motor *b,uint32_t now){
 b->clock=now;
 while(b->head<b->tail&&(int32_t)(now-b->due[b->head])>=0){
  unsigned i=b->head++;if(b->cancelled_frame[i])continue;DM_Frame f=b->frame[i];
  if(f.id==0x7ff){uint32_t u;
   if(f.data[2]==0x55){write_reg(b,f.data[3],le(f.data+4));u=le(f.data+4);if(b->drop_ack==f.data[3])continue;if(b->wrong_ack==f.data[3])u^=1u;}
   else {u=readreg(b,f.data[3]);if(b->bad_readback&&(b->mode_written||(b->ki_written&&f.data[3]==0x1a)||(b->kp_written&&f.data[3]==0x19)||(b->bw_written&&f.data[3]==0x20))&&b->bad_readback==f.data[3])u=f.data[3]==0x0a?1:(u==0?bits(1.0f):0);}
   f.id=m->config.master_id;f.len=8;for(unsigned k=0;k<4;k++)f.data[4+k]=(uint8_t)(u>>(8*k));DM_OnFrame(m,&f,now);
  }else if(f.id==DM_ControlId(1,(uint8_t)b->mode)){
   if(special(&f)){
    if(f.data[7]==0xfd){b->disables++;if(b->enabled)b->position+=b->relax;b->enabled=false;b->velocity=0;}
    else {CHECK(b->mode==EXPECTED_NATIVE_MODE&&m->mode_verified&&b->primed);CHECK(RC_YAW_NATIVE_SPEED_SERVO?fabsf(b->goal)<1e-7f:fabsf(b->goal-b->position)<=m->settle_tolerance+.0004f);b->enables++;b->enabled=true;}
   }else{
    CHECK(b->mode==EXPECTED_NATIVE_MODE);b->position_frames++;
    float p=RC_YAW_NATIVE_SPEED_SERVO?b->position:value(le(f.data));
    float vmax=RC_YAW_NATIVE_SPEED_SERVO?DM_COMMAND_LIMIT_RAD_S:value(le(f.data+4));
    float requested=value(le(f.data));
    CHECK(isfinite(p)&&vmax>0&&vmax<=DM_COMMAND_LIMIT_RAD_S+.000001f);b->goal=p;b->primed=true;
    if(RC_YAW_NATIVE_SPEED_SERVO){CHECK(f.len==4&&fabsf(requested)<=DM_COMMAND_LIMIT_RAD_S+.000001f);b->goal=requested;}
    if(b->enabled){float desired=RC_YAW_NATIVE_SPEED_SERVO?requested:fmaxf(-vmax,fminf(vmax,(p-b->position)*100));float a=(fabsf(desired)>fabsf(b->velocity)?b->acc:-b->dec)*1000/b->gr;
     b->velocity+=fmaxf(-a*.01f,fminf(a*.01f,desired-b->velocity));float next=b->position+b->velocity*.01f;
     if(!RC_YAW_NATIVE_SPEED_SERVO&&(p-b->position)*(p-next)<=0){next=p;b->velocity=0;}b->position=next;}

   }
   if(!b->drop_feedback&&m->limits.pmax>0&&m->limits.vmax>0&&m->limits.tmax>0){DM_Frame r=feedback(m,b->position,b->velocity,0,b->enabled?1:0);DM_OnFrame(m,&r,now);}
  }
 }
}
static void tick(DM_Controller *m,Motor *b,uint32_t t,bool renew){b->clock=t;pump(m,b,t);if(renew&&m->state<=DM_RUNNING)CHECK(DM_ManualJog(m,.1f,t));DM_Poll(m,t);}
static uint32_t running(DM_Controller *m,Motor *b){CHECK(DM_ManualJog(m,.1f,100));uint32_t t=100;
 for(unsigned i=0;i<200&&m->state!=DM_RUNNING&&m->state!=DM_FAULT;i++,t+=10)tick(m,b,t,true);
 CHECK(m->state==DM_RUNNING&&m->mode==EXPECTED_NATIVE_MODE&&m->mode_verified);return t;}
static void test_packets(void){DM_Frame f;CHECK(DM_ControlId(1,1)==1&&DM_ControlId(1,2)==0x101&&DM_ControlId(1,3)==0x201&&DM_ControlId(1,4)==0x301);
 CHECK(DM_PackPositionVelocity(1,1.25f,.1f,&f)&&f.id==0x101&&f.len==8&&value(le(f.data))==1.25f&&value(le(f.data+4))==.1f);
 CHECK(!DM_PackPositionVelocity(0,0,.1f,&f)&&!DM_PackPositionVelocity(16,0,.1f,&f));CHECK(!DM_PackPositionVelocity(1,NAN,.1f,&f));
 CHECK(!DM_PackPositionVelocity(1,0,0,&f)&&!DM_PackPositionVelocity(1,0,-.1f,&f)&&!DM_PackPositionVelocity(1,0,.101f,&f));}
static void test_prepare(void){for(unsigned mode=1;mode<=4;mode++){
 DM_Controller m;Motor b;setup(&m,&b,mode);b.enabled=true;CHECK(DM_Prepare(&m,100));uint32_t t=100;
 for(unsigned i=0;i<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_DONE&&m.prepared&&m.mode_verified&&!m.mode_uncertain&&m.mode==EXPECTED_NATIVE_MODE);CHECK(b.writes==7u+(RC_YAW_NATIVE_KI_TUNING?1u:0u)+(RC_YAW_NATIVE_KP_TUNING?1u:0u)+(RC_YAW_NATIVE_BW_TUNING?1u:0u)&&b.enables==0&&!b.enabled&&t<2100);
 CHECK(b.oc<=.1f&&b.vmax==1&&b.timeout==2000&&fabsf(b.acc-.004f)<1e-7f&&fabsf(b.dec+.004f)<1e-7f&&b.maxspeed<=1.2f);
 CHECK(m.native_speed_kp==(RC_YAW_NATIVE_KP_TUNING?(float)RC_YAW_NATIVE_KP_ASR:.00372f)&&m.native_position_kp==10&&m.native_filter_bw==(RC_YAW_NATIVE_BW_TUNING?(float)RC_YAW_NATIVE_BW_HZ:20));}}
static void test_run_stop(void){DM_Controller m;Motor b;setup(&m,&b,1);uint32_t t=running(&m,&b),start=t;CHECK(b.enables==1&&b.primed);
 for(;t<start+500&&m.state==DM_RUNNING;t+=10)tick(&m,&b,t,true);
 CHECK(m.state==DM_RUNNING&&m.command_velocity>.09f);b.relax=.0004f;b.clock=t;DM_Stop(&m,t);float goal=m.final_target;
 CHECK(m.state==DM_STOPPING&&m.stop_duration_ms>=469&&m.stop_budget_ms>=m.stop_duration_ms+1500);
 for(unsigned i=0;i<350&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){CHECK(DM_ManualJog(&m,.1f,t));tick(&m,&b,t,false);CHECK(m.final_target==goal);}
 CHECK(m.state==DM_DONE&&!b.enabled&&m.final_target==goal);CHECK(fabsf(m.pre_disable_error)<=m.settle_tolerance);
 CHECK(fabsf(m.post_disable_error)<.0013f);unsigned enables=b.enables;CHECK(DM_ManualJog(&m,.1f,t)&&m.state==DM_DONE&&b.enables==enables);
 CHECK(DM_ManualJog(&m,0,t)&&!m.intent_latched);CHECK(DM_ManualJog(&m,-.1f,t+1)&&m.state!=DM_DONE);}
static void test_cancels(void){for(unsigned scenario=0;scenario<10;scenario++){
 DM_Controller m;Motor b;setup(&m,&b,1);CHECK(DM_ManualJog(&m,.1f,100));uint32_t t=100;bool hit=false;
 for(unsigned i=0;i<200&&m.state!=DM_FAULT;i++,t+=10){tick(&m,&b,t,true);
  bool when=scenario==0?(m.state==DM_PRECHECK&&m.step==0):scenario==1?(m.state==DM_PRECHECK&&m.step==5):
   scenario==2?(m.state==DM_WAIT_DISABLED):scenario==3?(m.state==DM_PRECHECK&&m.request_opcode==0x55&&m.write_index==0):
   scenario==4?(m.state==DM_PRECHECK&&m.request_opcode==0x33&&m.write_index==0&&b.writes>0):
   scenario==5?(m.state==DM_PRECHECK&&m.request_opcode==0x55&&m.request_register==0x0a):
   scenario==6?(m.state==DM_PRECHECK&&m.request_opcode==0x33&&m.request_register==0x0a&&b.mode_written):
   scenario==7?(m.state==DM_WAIT_DISABLED&&m.mode_verified):scenario==8?m.state==DM_WAIT_PRIMED:m.state==DM_WAIT_ENABLED;
  if(when){hit=true;b.cancelled=true;CHECK(DM_CancelManual(&m,t));break;}}
 CHECK(hit);for(unsigned i=0;i<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_DONE&&!b.enabled&&b.enables==0);CHECK(DM_ManualJog(&m,.1f,t)&&m.state==DM_DONE);
 }}
static void test_failures(void){for(unsigned scenario=0;scenario<5;scenario++){
 DM_Controller m;Motor b;setup(&m,&b,1);if(scenario==0)b.drop_ack=0x0a;if(scenario==1)b.bad_readback=0x0a;if(scenario==2)b.mode=0;if(scenario==3)b.speedkp=0;if(scenario==4)b.bus=15;
 CHECK(DM_Prepare(&m,100));uint32_t t=100;for(unsigned i=0;i<200&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_FAULT&&b.enables==0);if(scenario<2){for(unsigned i=0;i<10;i++,t+=10)tick(&m,&b,t,false);CHECK(!b.enabled&&m.mode_uncertain);}
 }}
static void test_guards(void){for(unsigned scenario=0;scenario<7;scenario++){
 DM_Controller m;Motor b;setup(&m,&b,2);uint32_t t=running(&m,&b);b.clock=t;m.last_poll=t;m.manual_ms=t;
 if(scenario<4){DM_Frame f=feedback(&m,m.target_position+(scenario==2?.101f:0),scenario==0?.151f:0,scenario==1?1.6f:0,1);if(scenario==3)f.data[6]=65;DM_OnFrame(&m,&f,t);
 CHECK(m.state==DM_FAULT&&m.fault==(scenario==0?DM_TOO_FAST:scenario==1?DM_OVER_TORQUE:scenario==2?DM_TRACKING:DM_TOO_HOT));}
 else if(scenario==4){m.last_poll=t-31;DM_Poll(&m,t);CHECK(m.state==DM_FAULT&&m.fault==DM_LOOP_LATE);}
 else if(scenario==5){m.last_rx=t-100;DM_Poll(&m,t);CHECK(m.state==DM_FAULT&&m.fault==DM_NO_FEEDBACK);}
 else {m.manual_ms=t-150;DM_Poll(&m,t);CHECK(m.state==DM_STOPPING);}
 }}
static void test_wrap_and_proof(void){DM_Controller m;Motor b;setup(&m,&b,1);uint32_t t=UINT32_MAX-500u;CHECK(DM_Prepare(&m,t));
 for(unsigned i=0;i<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_DONE&&b.enables==0);
 setup(&m,&b,1);CHECK(!DM_ManualJog(&m,.101f,100)&&!DM_ManualJog(&m,NAN,100));CHECK(DM_Prepare(&m,100));
 for(t=100;t<1500&&m.state!=DM_WAIT_DISABLED;t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_WAIT_DISABLED);
 DM_Frame f=feedback(&m,b.position,0,0,0);m.last_poll=t;b.clock=t;DM_OnFrame(&m,&f,t);unsigned zero=m.zero_samples;DM_OnFrame(&m,&f,t);CHECK(m.zero_samples==zero&&b.writes==0);
}
static void test_ki_configuration(void){
 DM_Controller m;Motor b;setup(&m,&b,1);uint32_t t=100;
 for(unsigned repeat=0;repeat<3;repeat++){
  CHECK(DM_Prepare(&m,t));
  for(unsigned n=0;n<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;n++,t+=10)tick(&m,&b,t,false);
  CHECK(m.state==DM_DONE&&m.mode_verified&&b.enables==0);
  CHECK(b.speedki==(RC_YAW_NATIVE_KI_TUNING?(float)RC_YAW_NATIVE_KI_ASR:.002f));
  CHECK(m.native_speed_ki==b.speedki);
  unsigned count=0,last=0;for(unsigned i=0;i<b.tail;i++)if(b.frame[i].id==0x7ff&&b.frame[i].data[2]==0x55){
   last=b.frame[i].data[3];if(last==0x1a){count++;CHECK(le(b.frame[i].data+4)==bits((float)RC_YAW_NATIVE_KI_ASR));}}
  CHECK(last==0x0a&&count==(RC_YAW_NATIVE_KI_TUNING?repeat+1u:0u));t+=10;
 }
#if RC_YAW_NATIVE_KI_TUNING
 for(unsigned scenario=0;scenario<4;scenario++){
  setup(&m,&b,1);if(scenario==0)b.drop_ack=0x1a;if(scenario==1)b.bad_readback=0x1a;
  CHECK(DM_Prepare(&m,100));bool cancelled=false;
  for(t=100;t<2100&&m.state!=DM_DONE&&m.state!=DM_FAULT;t+=10){
   tick(&m,&b,t,false);
   if(scenario>=2&&!cancelled&&m.state==DM_PRECHECK&&m.request_register==0x1a&&
      m.request_opcode==(scenario==2?0x55:0x33)){
    cancelled=true;b.cancelled=true;CHECK(DM_CancelManual(&m,t));
    DM_Frame late={.id=0,.len=8,.data={1,0,0x55,0x1a,0,0,0,0}};
    uint32_t u=bits((float)RC_YAW_NATIVE_KI_ASR);for(unsigned k=0;k<4;k++)late.data[4+k]=(uint8_t)(u>>(8*k));
    DM_OnFrame(&m,&late,t);late.data[2]=0x33;DM_OnFrame(&m,&late,t);
   }
  }
  if(scenario<2)CHECK(m.state==DM_FAULT&&m.fault==(scenario==0?DM_PARAMETER_TIMEOUT:DM_BAD_PARAMETER));
  else CHECK(cancelled&&m.state==DM_DONE);
  CHECK(!b.mode_written&&b.enables==0&&!m.mode_verified);
 }
#endif
}
static void test_kp_configuration(void){
 DM_Controller m;Motor b;setup(&m,&b,1);uint32_t t=100;
 for(unsigned repeat=0;repeat<3;repeat++){
  CHECK(DM_Prepare(&m,t));
  for(unsigned n=0;n<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;n++,t+=10)tick(&m,&b,t,false);
  CHECK(m.state==DM_DONE&&m.mode_verified&&b.enables==0);
  CHECK(b.speedkp==(RC_YAW_NATIVE_KP_TUNING?(float)RC_YAW_NATIVE_KP_ASR:.00372f));CHECK(m.native_speed_kp==b.speedkp);
  CHECK(b.speedki==(RC_YAW_NATIVE_KI_TUNING?(float)RC_YAW_NATIVE_KI_ASR:.002f));
  unsigned count=0,last=0;for(unsigned i=0;i<b.tail;i++)if(b.frame[i].id==0x7ff&&b.frame[i].data[2]==0x55){
   last=b.frame[i].data[3];if(last==0x19){count++;CHECK(le(b.frame[i].data+4)==bits((float)RC_YAW_NATIVE_KP_ASR));}}
  CHECK(last==0x0a&&count==(RC_YAW_NATIVE_KP_TUNING?repeat+1u:0u));t+=10;
 }
#if RC_YAW_NATIVE_KP_TUNING
 for(unsigned scenario=0;scenario<5;scenario++){
  setup(&m,&b,1);if(scenario==0)b.drop_ack=0x19;if(scenario==1)b.wrong_ack=0x19;if(scenario==2)b.bad_readback=0x19;
  CHECK(DM_Prepare(&m,100));bool cancelled=false;
  for(t=100;t<2100&&m.state!=DM_DONE&&m.state!=DM_FAULT;t+=10){
   tick(&m,&b,t,false);
   if(scenario>=3&&!cancelled&&m.state==DM_PRECHECK&&m.request_register==0x19&&
      m.request_opcode==(scenario==3?0x55:0x33)){
    cancelled=true;b.cancelled=true;CHECK(DM_CancelManual(&m,t));
    DM_Frame late={.id=0,.len=8,.data={1,0,0x55,0x19,0,0,0,0}};
    uint32_t u=bits((float)RC_YAW_NATIVE_KP_ASR);for(unsigned k=0;k<4;k++)late.data[4+k]=(uint8_t)(u>>(8*k));
    DM_OnFrame(&m,&late,t);late.data[2]=0x33;DM_OnFrame(&m,&late,t);
   }
  }
  if(scenario<3)CHECK(m.state==DM_FAULT&&m.fault==(scenario==0?DM_PARAMETER_TIMEOUT:DM_BAD_PARAMETER));
  else CHECK(cancelled&&m.state==DM_DONE);
  CHECK(!b.mode_written&&b.enables==0&&!m.mode_verified);
 }
#endif
}
static void test_receive_lease_boundary(void){for(unsigned scenario=0;scenario<2;scenario++){
 DM_Controller m;Motor b;setup(&m,&b,1);CHECK(DM_ManualJog(&m,.1f,100));uint32_t t=100;
 DM_State wanted=scenario?DM_WAIT_ENABLED:DM_WAIT_PRIMED;
 for(unsigned i=0;i<200&&m.state!=wanted&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,true);
 CHECK(m.state==wanted);t+=10;m.last_poll=t;m.manual_ms=t-150u;b.clock=t;b.cancelled=true;
 unsigned enables=0;for(unsigned i=0;i<b.tail;i++)if(special(&b.frame[i])&&b.frame[i].data[7]==0xfc)enables++;
 DM_Frame f=feedback(&m,b.position,0,0,scenario?1:0);DM_OnFrame(&m,&f,t);
 CHECK(m.manual_cancel&&m.state!=DM_RUNNING&&m.state!=DM_WAIT_ENABLED);
 unsigned after=0;for(unsigned i=0;i<b.tail;i++)if(special(&b.frame[i])&&b.frame[i].data[7]==0xfc)after++;
 CHECK(after==enables);DM_Poll(&m,t);CHECK(m.state!=DM_RUNNING);
 for(unsigned i=0;i<80&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_DONE&&!b.enabled&&b.enables==0);
}}
static uint32_t prepared(DM_Controller *m,Motor *b,uint32_t start){
 CHECK(DM_Prepare(m,start));uint32_t t=start;
 for(unsigned i=0;i<200&&m->state!=DM_DONE&&m->state!=DM_FAULT;i++,t+=10)tick(m,b,t,false);
 CHECK(m->state==DM_DONE&&m->prepared);return t;
}
static uint32_t trial_running(DM_Controller *m,Motor *b,uint32_t start,uint32_t duration){
 setup(m,b,2);uint32_t t=prepared(m,b,start);CHECK(DM_SetManualTrial(m,duration,t));
 CHECK(DM_ManualJog(m,.1f,t));
 for(unsigned i=0;i<200&&m->state!=DM_RUNNING&&m->state!=DM_FAULT;i++,t+=10)tick(m,b,t,true);
 CHECK(m->state==DM_RUNNING&&m->trial_run_ms==duration&&m->trial_pending_ms==0&&m->trial_window_active&&!m->trial_dwell_complete);return t;
}
static void test_trial_setter(void){
 DM_Controller m;Motor b;setup(&m,&b,2);CHECK(!DM_SetManualTrial(&m,250,100));uint32_t t=prepared(&m,&b,100);unsigned sent=b.tail;
 CHECK(!DM_SetManualTrial(NULL,250,t));CHECK(!DM_SetManualTrial(&m,0,t)&&!DM_SetManualTrial(&m,249,t)&&!DM_SetManualTrial(&m,501,t));
 CHECK(!DM_SetManualTrial(&m,250,m.last_rx+100u));
 m.armed=true;CHECK(!DM_SetManualTrial(&m,250,t));m.armed=false;
 m.mode_verified=false;CHECK(!DM_SetManualTrial(&m,250,t));m.mode_verified=true;
 m.prepared=false;CHECK(!DM_SetManualTrial(&m,250,t));m.prepared=true;
 m.mode_uncertain=true;CHECK(!DM_SetManualTrial(&m,250,t));m.mode_uncertain=false;
 m.feedback.status=1;CHECK(!DM_SetManualTrial(&m,250,t));m.feedback.status=0;
 m.feedback.velocity=.01f;CHECK(!DM_SetManualTrial(&m,250,t));m.feedback.velocity=0;
 m.fault=DM_EMERGENCY;CHECK(!DM_SetManualTrial(&m,250,t));m.fault=DM_OK;
 CHECK(DM_SetManualTrial(&m,250,t)&&m.trial_pending_ms==250&&b.tail==sent);
 CHECK(DM_Prepare(&m,t));CHECK(m.trial_pending_ms==250&&m.trial_run_ms==0);
 for(unsigned i=0;i<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_DONE&&m.trial_pending_ms==250&&b.enables==0);
 CHECK(DM_Reset(&m)&&m.trial_pending_ms==0&&m.trial_run_ms==0&&!m.trial_window_active&&!m.trial_dwell_complete);
}
static void test_trial_timing(void){for(unsigned variant=0;variant<3;variant++){
 DM_Controller m;Motor b;uint32_t duration=variant==1?500:250;
 uint32_t t=trial_running(&m,&b,variant==2?UINT32_MAX-2000u:100,duration),start=m.run_at;float origin=m.trial_origin;
 for(unsigned i=0;i<70&&m.state==DM_RUNNING;i++,t+=10){tick(&m,&b,t,true);CHECK(m.trial_origin==origin);if((uint32_t)(t-start)<duration)CHECK(m.state==DM_RUNNING);}
 CHECK(m.state==DM_STOPPING&&m.stop_started-start==duration&&m.trial_dwell_complete);float goal=m.final_target;
 for(unsigned i=0;i<250&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){CHECK(DM_ManualJog(&m,.1f,t));tick(&m,&b,t,false);CHECK(m.final_target==goal&&m.trial_origin==origin);}
 CHECK(m.state==DM_DONE&&!m.trial_window_active&&m.final_target==goal&&m.trial_dwell_complete);
 CHECK(DM_ManualJog(&m,.1f,t)&&m.state==DM_DONE&&m.trial_dwell_complete);
 CHECK(DM_ManualJog(&m,0,t));CHECK(DM_ManualJog(&m,.1f,t));CHECK(m.trial_pending_ms==0&&m.trial_run_ms==0&&!m.trial_window_active&&!m.trial_dwell_complete);
}}
static void test_trial_guards(void){for(unsigned scenario=0;scenario<5;scenario++){
 DM_Controller m;Motor b;uint32_t t=trial_running(&m,&b,100,500);b.clock=t;
 if(scenario<2){
  uint32_t at=m.enabled_at+DM_TRIAL_ENABLE_MS;m.last_poll=m.last_rx=m.manual_ms=at;b.clock=at;
  if(scenario==0){m.state=DM_WAIT_ENABLED;m.state_at=at;DM_Frame f=feedback(&m,m.target_position,0,0,1);DM_OnFrame(&m,&f,at);}
  else {m.state=DM_SETTLING;m.stop_started=at;m.stop_budget_ms=9999;DM_Poll(&m,at);}
  CHECK(m.state==DM_FAULT&&m.fault==DM_STOP_TIMEOUT);DM_Frame last=b.frame[b.tail-1];CHECK(special(&last)&&last.data[7]==0xfd);
 }else if(scenario==2){m.manual_ms=t-150u;m.last_poll=t;DM_Frame f=feedback(&m,m.target_position,0,0,1);DM_OnFrame(&m,&f,t);CHECK(m.state==DM_STOPPING&&(uint32_t)(t-m.run_at)<500u&&!m.trial_dwell_complete);}
 else if(scenario==3){m.target_position=m.trial_origin+.121f;m.last_poll=t;DM_Frame f=feedback(&m,m.target_position,0,0,1);DM_OnFrame(&m,&f,t);CHECK(m.state==DM_FAULT&&m.fault==DM_TOO_FAR);}
 else {b.cancelled=true;CHECK(DM_CancelManual(&m,t));CHECK(m.state==DM_STOPPING&&!m.trial_dwell_complete);}
}}
static void test_trial_hard_boundary_and_cancel(void){
 DM_Controller m;Motor b;uint32_t t=trial_running(&m,&b,100,250);
 uint32_t edge=m.enabled_at+DM_TRIAL_ENABLE_MS;
 m.state=DM_SETTLING;m.stop_started=edge-1;m.stop_budget_ms=9999;m.last_poll=m.last_rx=m.manual_ms=edge-1;m.servo_at=edge-11;b.clock=edge-1;
 DM_Poll(&m,edge-1);CHECK(m.state==DM_SETTLING);
 m.last_poll=m.last_rx=edge;b.clock=edge;DM_Poll(&m,edge);CHECK(m.state==DM_FAULT&&m.fault==DM_STOP_TIMEOUT);
 setup(&m,&b,2);t=prepared(&m,&b,100);CHECK(DM_SetManualTrial(&m,250,t));CHECK(DM_ManualJog(&m,.1f,t));
 b.cancelled=true;CHECK(DM_CancelManual(&m,t));
 for(unsigned i=0;i<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_DONE&&b.enables==0&&m.trial_pending_ms==0&&!m.trial_window_active);
 t=trial_running(&m,&b,UINT32_MAX-2000u,500);(void)t;
 m.enabled_at=UINT32_MAX-500u;edge=m.enabled_at+DM_TRIAL_ENABLE_MS;
 m.state=DM_WAIT_PRIMED;m.prime_at=edge-10;m.prime_sent=true;m.state_at=edge;m.last_poll=m.manual_ms=edge;b.clock=edge;
 unsigned sent=b.tail;DM_Frame f=feedback(&m,m.target_position,0,0,0);DM_OnFrame(&m,&f,edge);
 CHECK(m.state==DM_FAULT&&m.fault==DM_STOP_TIMEOUT&&b.tail==sent+1&&special(&b.frame[b.tail-1])&&b.frame[b.tail-1].data[7]==0xfd);
}
static void test_trial_dwell_history(void){
 DM_Controller m;Motor b;uint32_t t=trial_running(&m,&b,100,250),start=m.run_at;
 for(unsigned i=0;i<30&&m.state==DM_RUNNING;i++,t+=10)tick(&m,&b,t,true);
 CHECK(m.state==DM_STOPPING&&m.trial_dwell_complete&&(uint32_t)(m.stop_started-start)>=250u&&(uint32_t)(m.stop_started-start)<=280u);
 CHECK(DM_ManualJog(&m,.1f,t)&&m.trial_dwell_complete);
 b.clock=t;DM_Emergency(&m,DM_EMERGENCY,t);CHECK(m.state==DM_FAULT&&m.trial_dwell_complete);
 m.now=t+300u;m.have_feedback=false;CHECK(DM_Reset(&m)&&!m.trial_dwell_complete);
 t=trial_running(&m,&b,100,500);b.clock=t;DM_Stop(&m,t);CHECK(m.state==DM_STOPPING&&!m.trial_dwell_complete);
}
static void test_terminal_and_deadlines(void){
 DM_Controller m;Motor b;setup(&m,&b,1);m.config.motor_id=0;b.clock=100;DM_Emergency(&m,DM_EMERGENCY,100);CHECK(b.tail==0);
 setup(&m,&b,2);uint32_t t=running(&m,&b);m.state=DM_DONE;m.final_target=m.target_position;float goal=m.final_target;
 m.pre_disable_error=.0001f;DM_Frame off=feedback(&m,goal+.003f,0,0,0);DM_OnFrame(&m,&off,t);
 CHECK(m.final_target==goal&&m.pre_disable_error==.0001f&&fabsf(m.post_disable_error+.003f)<.0004f);
 setup(&m,&b,1);CHECK(DM_Prepare(&m,100));b.clock=100;DM_Poll(&m,100);
 DM_Frame late={.id=0,.len=8,.data={1,0,0x33,0x0a,1,0,0,0}};
 m.last_poll=250;DM_OnFrame(&m,&late,250);CHECK(m.state==DM_FAULT&&m.fault==DM_PARAMETER_TIMEOUT&&b.enables==0);
 setup(&m,&b,2);t=running(&m,&b);b.clock=t;m.command_velocity=.1f;DM_Stop(&m,t);
 uint32_t duration=m.stop_duration_ms,budget=m.stop_budget_ms;CHECK(duration>=469&&duration<=470&&budget==duration+1700);
 m.state=DM_SETTLING;m.last_poll=t+budget;m.last_rx=t+budget;m.manual_ms=t+budget;b.clock=t+budget;
 DM_Poll(&m,t+budget);CHECK(m.state==DM_FAULT&&m.fault==DM_STOP_TIMEOUT);
 setup(&m,&b,1);m.config.kp=NAN;m.config.kd=NAN;CHECK(DM_Prepare(&m,100));
}
static void test_bandwidth_configuration(void){
#if RC_YAW_NATIVE_BW_TUNING
 for(unsigned scenario=0;scenario<3;scenario++){
  DM_Controller m;Motor b;setup(&m,&b,3);
  if(scenario==0){b.drop_ack=0x20;}if(scenario==1)b.wrong_ack=0x20;if(scenario==2)b.bad_readback=0x20;
  CHECK(DM_Prepare(&m,100));uint32_t t=100;
  for(unsigned i=0;i<250&&m.state!=DM_FAULT&&m.state!=DM_DONE;i++,t+=10)tick(&m,&b,t,false);
  CHECK(m.state==DM_FAULT&&b.enables==0&&!b.mode_written);
 }
#endif
}
static void test_supply_minimum(void){
 /* Official V1.4 manual p7 requires >=20V for both24V and48V variants. */
 for(unsigned variant=0;variant<2;variant++)for(unsigned voltage=0;voltage<3;voltage++){
  DM_Controller m;Motor b;setup(&m,&b,2);m.config.supply_24v_verified=variant!=0;
  b.bus=voltage==0?15.615f:voltage==1?19.999f:20.0f;
  CHECK(DM_Prepare(&m,100));uint32_t t=100;
  for(unsigned i=0;i<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
  if(voltage<2)CHECK(m.state==DM_FAULT&&m.fault==DM_BAD_PARAMETER&&m.parameter_register==0x3c&&b.enables==0&&b.writes==0);
  else CHECK(m.state==DM_DONE&&m.prepared&&b.enables==0);
 }
}
int main(void){test_bandwidth_configuration();test_supply_minimum();test_trial_setter();test_trial_timing();test_trial_guards();test_trial_hard_boundary_and_cancel();test_trial_dwell_history();test_packets();DM_Controller m;Motor b;setup(&m,&b,1);CHECK(DM_Prepare(&m,100));if(!DM_Active(&m)){printf("%u checks, %u failures\n",checks,failures);return EXIT_FAILURE;}
 test_prepare();test_run_stop();test_ki_configuration();test_kp_configuration();test_terminal_and_deadlines();test_receive_lease_boundary();test_cancels();test_failures();test_guards();test_wrap_and_proof();printf("%u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;}

#include "mechanism_parallel.h"
#include <math.h>
#include <string.h>
/* Exact zero-order-hold solution of three cascaded equal time constants.
 * No numerical overshoot for a constant target, and no acceleration reset on release. */
float PV_FilterStep(PV_Filter *f,float target,float dt,float tau){
 float q=dt/tau,e=expf(-q),a=f->x1-target,b=f->x2-target,c=f->x3-target;
 f->x1=target+a*e;f->x2=target+(b+a*q)*e;f->x3=target+(c+b*q+.5f*a*q*q)*e;
 return f->x3;
}
void PV_Init(PV_State *s,MR_Output out,void *ctx){memset(s,0,sizeof *s);s->output=out;s->context=ctx;s->fault_axis=255;}
const char *PV_FaultName(PV_FaultReason reason){
 static const char *const names[]={"NONE","COMMAND_TIMEOUT","LOOP_LATE","NOT_READY","OUTPUT_BLOCKED"};
 return (unsigned)reason<sizeof names/sizeof names[0]?names[reason]:"UNKNOWN";
}
static void retry(PV_State *s){
 for(unsigned a=0;a<3;a++)if(s->pending_stop&(1u<<a))
  if(s->output(s->context,a,0))s->pending_stop&=(uint8_t)~(1u<<a);
}
void PV_Stop(PV_State *s,uint32_t now){
 (void)now;s->pending_stop|=s->active;s->armed=false;s->linked_jog=s->yaw_holding=false;s->active=0;s->paired_ramp=false;s->attempted=0;
 memset(s->dispatched,0,sizeof s->dispatched);memset(s->step,0,sizeof s->step);
 memset(s->target,0,sizeof s->target);memset(s->phase,0,sizeof s->phase);memset(s->filter,0,sizeof s->filter);
 if(s->output)retry(s);
}
static void fault(PV_State *s,PV_FaultReason reason,unsigned axis,uint32_t now){
 if(s->fault_reason==PV_FAULT_NONE){s->fault_reason=reason;s->fault_axis=(uint8_t)axis;s->fault_at=now;}
 s->fault=true;PV_Stop(s,now);
}
bool PV_Reset(PV_State *s){if(s->armed||s->active||s->pending_stop)return false;s->fault=false;s->fault_reason=PV_FAULT_NONE;s->fault_axis=255;s->fault_at=0;return true;}
bool PV_Arm(PV_State *s,uint32_t now,uint8_t ready){
 if(!s->output||s->armed||s->fault||s->pending_stop||(ready&7)!=7)return false;
 s->armed=true;s->have_sequence=false;s->last_command=s->last_poll=now;s->last_dispatch=now-13u;s->blocked=false;return true;
}
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
/* Both paths use the identical release edge and stepper ramp. Only a
 * strictly newer, complete UV can grant time, direction or speed. */
static bool update_vector(PV_State *s,uint16_t seq,const int16_t value[3],uint32_t now,bool release_only){
#else
bool PV_Command(PV_State *s,uint16_t seq,const int16_t value[3],uint32_t now){
#endif
 if(!s->armed||s->fault)return false;
 if((uint32_t)(now-s->last_command)>=150u){fault(s,PV_COMMAND_TIMEOUT,255,now);return false;}
 uint16_t delta=(uint16_t)(seq-s->sequence);
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
 if(release_only){
  if(!s->linked_jog||!s->have_sequence||delta)return false;
  for(unsigned a=0;a<3;a++)if(value[a]&&value[a]!=s->target[a])return false;
 }else
#endif
 if(s->have_sequence&&(!delta||delta>=0x8000u))return false;
 for(unsigned a=0;a<3;a++){int limit=a==MR_YAW?MR_YAW_MAX_EFFORT:RC_PARALLEL_STEP_MAX;if(value[a]<-limit||value[a]>limit)return false;}
 /* MP_Service runs before PV_Poll. Accept the stop edge now so a
  * just-enabled J cannot transmit its first speed after key-up. This
  * path never dispatches a nonzero target or advances the K/L cursor. */
 int16_t prior=s->dispatched[MR_YAW];
 if(s->linked_jog&&s->phase[MR_YAW]==1&&(prior==650||prior==-650)&&
    value[MR_YAW]*prior<=0){
  if(!s->output(s->context,MR_YAW,0)){fault(s,PV_OUTPUT_BLOCKED,MR_YAW,now);return false;}
  s->dispatched[MR_YAW]=0;s->phase[MR_YAW]=2;s->filter[MR_YAW]=(PV_Filter){0};
 }
 /* Cancel stored acceleration on a stepper release/reversal. Starting from
  * the last accepted output prevents a short tap accelerating after key-up. */
 for(unsigned a=MR_LIFT;a<=MR_EXTEND;a++){
  if(s->phase[a]==1&&s->target[a]*s->direction[a]>0&&value[a]*s->direction[a]<=0){
   float v=s->dispatched[a];s->filter[a]=(PV_Filter){v,v,v};
  }
 }
 memcpy(s->target,value,sizeof s->target);
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
 if(release_only)return true;
#endif
 s->sequence=seq;s->have_sequence=true;s->last_command=now;return true;
}
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
bool PV_Command(PV_State *s,uint16_t seq,const int16_t value[3],uint32_t now){
 return update_vector(s,seq,value,now,false);
}
bool PV_ReleaseAxes(PV_State *s,uint16_t seq,uint8_t mask,uint32_t now){
 if(!mask||mask>7)return false;
 int16_t reduced[3];
 for(unsigned i=0;i<3;i++)reduced[i]=(mask&(1u<<i))?0:s->target[i];
 return update_vector(s,seq,reduced,now,true);
}
/* A finite quintic blend from the last accepted speed. Resolve short taps
 * without accumulating a filter tail. Peak slope is 1.875*delta/duration:
 * at most 28.85 RPM/s up, 39.90 RPM/s down before 0.1 RPM quantisation.
 * Every reversal must still pass phase 2 and the port's two fresh zeros. */
static void step_blend(PV_State *s,unsigned a,float goal,uint32_t now){
 PV_Ramp *r=&s->step[a-MR_LIFT];
 if(goal!=r->goal){
  r->from=s->dispatched[a];r->goal=goal;r->at=now;
 }
 const float span=fabsf(goal-r->from);
#if RC_COMPETITION_ARM
 /* Integrate a trapezoidal acceleration with rounded 10% edges. The
  * middle slope never exceeds the matching driver acceleration. */
 const float rpm10=a==MR_LIFT?RC_LIFT_SPEED_LIMIT_RPM10:RC_EXTEND_SPEED_LIMIT_RPM10;
 const float accel=a==MR_LIFT?RC_LIFT_ACCEL_RPM_S:RC_EXTEND_ACCEL_RPM_S;
 const float duration=fmaxf(goal==0?45.f:65.f,span*rpm10/(9.f*accel));
 const float u=fminf(1.f,(float)(now-r->at)/duration);
 const float w=u<.1f?u*u/.18f:u>.9f?1.f-(1.f-u)*(1.f-u)/.18f:(u-.05f)/.9f;
#else
 const float duration=goal==0?fmaxf(40.f,.47f*span):fmaxf(80.f,.65f*span);
 const float u=fminf(1.f,(float)(now-r->at)/duration);
 const float w=u*u*u*(10.f+u*(6.f*u-15.f));
#endif
 const float value=r->from+(goal-r->from)*w;
 s->filter[a]=(PV_Filter){value,value,value};
}
#endif
static bool dispatch_axis(PV_State *s,unsigned a,uint32_t now){
 if(s->phase[a]==1){
  float goal=s->target[a];if(goal*s->direction[a]<0)goal=0;
  /* The deployed X drivers resolve 0.1 RPM (10 effort units). Do not
   * stretch sub-resolution tails into repeated minimum-speed commands. */
  float cutoff=(a==MR_YAW||RC_COMPETITION_ARM)?.5f:9.5f;
  bool stopping=goal==0&&fabsf(s->filter[a].x1)<cutoff&&fabsf(s->filter[a].x2)<cutoff&&fabsf(s->filter[a].x3)<cutoff;
  int16_t effort=stopping?0:(int16_t)lroundf(s->filter[a].x3);
  /* Keep the continuous filter, quantize only its output. Without this
   * MP_Output maps even 1/1000 to a full minimum-speed step. */
  if(!RC_COMPETITION_ARM&&a!=MR_YAW&&!stopping){
   effort=(int16_t)(10*lroundf(s->filter[a].x3*.1f));
   if(!effort&&goal!=0&&fabsf(goal)<10.f&&fabsf(s->filter[a].x3)>=.5f)
    effort=goal>0?10:-10;
  }
  /* Do not send zero (which initiates stop proof) during the first tiny ramp samples. */
  if(!stopping&&!effort)return true;
  if(effort)s->attempted|=(uint8_t)(1u<<a);
  if(!s->output(s->context,a,effort)){
   if(!s->blocked){s->blocked=true;s->blocked_at=now;}
   else if((uint32_t)(now-s->blocked_at)>=50u)fault(s,PV_OUTPUT_BLOCKED,a,now);
   return false;
  }
  s->dispatched[a]=effort;
  if(stopping){s->phase[a]=2;memset(&s->filter[a],0,sizeof s->filter[a]);}
 }
 return true;
}
void PV_Poll(PV_State *s,uint32_t now,uint8_t ready,uint8_t stopped){
 if(s->pending_stop)retry(s);
 if(!s->armed)return;
 uint32_t dt=now-s->last_poll;s->last_poll=now;
 if(dt>30u){fault(s,PV_LOOP_LATE,255,now);return;}
 if((uint32_t)(now-s->last_command)>=150u){fault(s,PV_COMMAND_TIMEOUT,255,now);return;}
 bool reversing=s->phase[MR_YAW]==2&&s->target[MR_YAW]*s->direction[MR_YAW]<0;
 /* For a paired K+L start, use the slower response for both axes. The
  * choice stays fixed until release so another key cannot accelerate a ramp. */
 if(!s->phase[MR_LIFT]&&!s->phase[MR_EXTEND])
  s->paired_ramp=s->target[MR_LIFT]&&s->target[MR_EXTEND];
 for(unsigned a=0;a<3;a++){
  if(s->phase[a]==2){if(stopped&(1u<<a)){
   /* Proved stop consumes the old yaw intent before any queued reversal. */
   if(a==MR_YAW&&!s->output(s->context,a,0)){fault(s,PV_OUTPUT_BLOCKED,a,now);return;}
   s->phase[a]=0;s->active&=(uint8_t)~(1u<<a);}else continue;}
  /* Drop only an unsubmitted tap. Once a write was even attempted, its
   * disposition may be unknown, so the normal stop proof remains mandatory. */
  bool skip_unplayed=(a==MR_YAW);
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
  skip_unplayed=true;
#endif
  if(skip_unplayed&&s->phase[a]==1&&!(s->attempted&(1u<<a))&&!s->dispatched[a]&&
     s->target[a]*s->direction[a]<=0){
   s->phase[a]=0;s->active&=(uint8_t)~(1u<<a);
   s->filter[a]=(PV_Filter){0};
  }
  if(!s->phase[a]&&s->target[a]){
   if(!(ready&(1u<<a))){fault(s,PV_NOT_READY,a,now);return;}
   s->attempted&=(uint8_t)~(1u<<a);
   if(a!=MR_YAW)s->step[a-MR_LIFT]=(PV_Ramp){0};
   s->direction[a]=s->target[a]>0?1:-1;s->phase[a]=1;s->active|=(uint8_t)(1u<<a);
  }
  if(s->phase[a]!=1)continue;
  if(!(ready&(1u<<a))){fault(s,PV_NOT_READY,a,now);return;}
  float goal=s->target[a];if(goal*s->direction[a]<0)goal=0;
  if(RC_YAW_HIGH_SPEED_OPERATION&&a==MR_YAW)s->filter[a]=(PV_Filter){goal,goal,goal};
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
  else if(a!=MR_YAW)step_blend(s,a,goal,now);
#endif
  else {
   float tau=a==MR_YAW?.08f:goal==0?.06f:a==MR_EXTEND&&!s->paired_ramp?.12f:.16f;
   (void)PV_FilterStep(&s->filter[a],goal,(float)dt*.001f,tau);
  }
 }
 /* The J drive generates its own CAN frames every 10 ms. Starting a
  * proved reversal needs no K/L slot. Keep the original
  * dispatch order and deadlines for all other requests. */
 bool wait=s->yaw_holding&&!(stopped&1u);
 int16_t goal=s->target[MR_YAW];
 bool resume=reversing&&s->yaw_holding&&(goal==650||goal==-650);
 bool early=s->linked_jog&&!s->blocked&&!wait&&s->phase[MR_YAW]==1&&resume;
 if(early&&!dispatch_axis(s,MR_YAW,now)){
  /* An unsuccessful attempt has unknown disposition. Keep this axis at
   * the head of the ordinary retry path, including its 50 ms fault. */
  s->cursor=MR_YAW;return;
 }
 if((uint32_t)(now-s->last_dispatch)<13u)return;
 unsigned a=s->cursor;
 if(a!=MR_YAW||(!early&&!wait)){
  if(!dispatch_axis(s,a,now))return;
 }else if(s->blocked){
  if((uint32_t)(now-s->blocked_at)>=50u)fault(s,PV_OUTPUT_BLOCKED,a,now);
  return;
 }
 s->blocked=false;s->last_dispatch=now;s->cursor=(uint8_t)((a+1)%3);
}

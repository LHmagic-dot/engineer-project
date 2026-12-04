#include "mechanism_remote.h"
#include <string.h>
static void retry_stop(MR_State *s){
 for(unsigned a=0;a<MR_AXIS_COUNT;a++)if(s->stop_pending_mask&(1u<<a)){
  if(s->cfg.output && s->cfg.output(s->cfg.context,a,0))s->stop_pending_mask&=(uint8_t)~(1u<<a);
  else s->fault=true;
 }
}
void MR_Init(MR_State *s,MR_Config c){
 memset(s,0,sizeof(*s));s->cfg=c;s->active_axis=255;
 s->valid=c.output && !(c.ready_mask&0xc0u) && c.command_timeout_ms>=50 && c.command_timeout_ms<=300 && c.max_jog_ms>=c.command_timeout_ms && c.max_jog_ms<=3000;
}
void MR_Stop(MR_State *s,uint32_t now){
 (void)now;s->armed=false;
 if(s->active_axis<MR_AXIS_COUNT)s->stop_pending_mask|=(uint8_t)(1u<<s->active_axis);
 s->active_axis=255;s->effort=0;s->continuous=false;retry_stop(s);
}
static void fault(MR_State *s,uint32_t now){s->fault=true;MR_Stop(s,now);}
bool MR_Reset(MR_State *s){
 if(!s->valid||s->armed||s->stop_pending_mask||s->active_axis!=255)return false;
 s->fault=false;return true;
}
bool MR_Arm(MR_State *s,uint32_t now){
 if(!s->valid||!s->cfg.ready_mask||s->fault||s->armed||s->stop_pending_mask)return false;
 s->armed=true;s->have_sequence=false;s->arm_ms=now;s->last_command_ms=now;return true;
}
void MR_Poll(MR_State *s,uint32_t now,uint8_t negative,uint8_t positive){
 if(s->stop_pending_mask)retry_stop(s);
 if(!s->armed)return;
 if((uint32_t)(now-s->last_command_ms)>=s->cfg.command_timeout_ms){fault(s,now);return;}
 if(s->active_axis>=MR_AXIS_COUNT)return;
 if((!s->continuous && (uint32_t)(now-s->jog_start_ms)>=s->cfg.max_jog_ms) ||
    (s->effort<0 && (negative&(1u<<s->active_axis))) ||
    (s->effort>0 && (positive&(1u<<s->active_axis))))fault(s,now);
}
static bool command(MR_State *s,uint16_t seq,unsigned axis,int16_t effort,uint32_t now,bool continuous){
 MR_Poll(s,now,0,0);
 if(!s->armed||s->fault||s->stop_pending_mask||(continuous && axis>MR_EXTEND)||axis>=MR_AXIS_COUNT||effort < -1000||effort>1000||!(s->cfg.ready_mask&(1u<<axis)))return false;
 uint16_t delta=(uint16_t)(seq-s->last_sequence);
 if(s->have_sequence && (!delta||delta>=0x8000u))return false;
 if(s->active_axis<MR_AXIS_COUNT && axis!=s->active_axis)return false;
 /* A new mode or direction requires a confirmed stop and a fresh arm. */
 if(s->active_axis<MR_AXIS_COUNT && (s->continuous!=continuous ||
    (effort && ((effort<0)!=(s->effort<0))))){MR_Stop(s,now);return false;}
 s->have_sequence=true;s->last_sequence=seq;s->last_command_ms=now;
 if(!effort){MR_Stop(s,now);return !s->stop_pending_mask;}
 if(s->active_axis==255)s->jog_start_ms=now;
 s->active_axis=(uint8_t)axis;s->effort=effort;s->continuous=continuous;
 if(!s->cfg.output(s->cfg.context,axis,effort)){fault(s,now);return false;}
 return true;
}

bool MR_Jog(MR_State *s,uint16_t seq,unsigned axis,int16_t effort,uint32_t now){
 return command(s,seq,axis,effort,now,false);
}
bool MR_Hold(MR_State *s,uint16_t seq,unsigned axis,int16_t effort,uint32_t now){
 return command(s,seq,axis,effort,now,true);
}

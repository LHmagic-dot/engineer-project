#include "mechanism_app.h"
#include "mechanism_remote.h"
#include "mechanism_port.h"
#include "uart_io.h"
#include <stdio.h>
static MR_State state;static uint32_t token,last_wheel_command;static bool wheel_command_seen;
static bool wheel_stop_pending,fault_handled;
static uint32_t wheel_stop_started,wheel_stop_retry;
static bool hex(const char *p,unsigned n,uint32_t *value){
 uint32_t v=0;for(unsigned i=0;i<n;i++){unsigned d;char c=p[i];if(c>='0'&&c<='9')d=(unsigned)(c-'0');else if(c>='A'&&c<='F')d=(unsigned)(c-'A'+10);else return false;v=(v<<4)|d;}*value=v;return true;
}
static void report(bool ok){
 char out[160];uint8_t neg,pos;MP_Limits(&neg,&pos);
 (void)snprintf(out,sizeof out,"U,ok=%u,ready=%02X,armed=%u,fault=%u,axis=%u,token=%08lX,seq=%04X,neg=%02X,pos=%02X,busy=%u\r",ok,MP_ReadyMask(HAL_GetTick()),state.armed,state.fault||MP_Fault(),state.active_axis,(unsigned long)token,state.last_sequence,neg,pos,MP_Busy());Uart1_Puts(out);
}
void Mechanism_Init(void){MP_Init();MR_Config c={0,150,2000,MP_Output,0};MR_Init(&state,c);}
void Mechanism_Stop(void){MR_Stop(&state,HAL_GetTick());MP_StopAll();}
void Mechanism_OnCan(const CanFrame_t *f){if((uint32_t)(HAL_GetTick()-f->received_ms)<300u)MP_OnCan(f,f->received_ms);}
void Mechanism_Service(void){
 uint32_t now=HAL_GetTick();MP_Service(now);uint8_t neg,pos;MP_Limits(&neg,&pos);
 if((state.armed||MP_Busy())&&(!MP_ChassisStill(now)||MP_Fault()||
  (state.active_axis<6 && !(MP_ReadyMask(now)&(1u<<state.active_axis))))){state.fault=true;MR_Stop(&state,now);}
 MR_Poll(&state,now,neg,pos);
 if(!state.fault)fault_handled=false;
 if(state.fault&&!fault_handled){fault_handled=true;wheel_stop_pending=true;wheel_stop_started=now;wheel_stop_retry=now-50u;MP_StopAll();}
 if(wheel_stop_pending){
  if((uint32_t)(now-wheel_stop_started)>=100u && MP_ChassisStoppedSince(now,wheel_stop_started))wheel_stop_pending=false;
  else if((uint32_t)(now-wheel_stop_retry)>=50u){wheel_stop_retry=now;(void)CanBridge_PriorityStopWheels();}
 }
}
bool Mechanism_Command(const char *s,unsigned n){
 if(!n||s[0]!='U')return false;
 uint32_t now=HAL_GetTick();bool ok=false;
 Mechanism_Service();
 if(n==2&&s[1]=='?')ok=true;
 else if(n==2&&s[1]=='S'){Mechanism_Stop();ok=true;}
 else if(n==2&&s[1]=='R')ok=!wheel_stop_pending&&MP_ChassisStill(now)&&MP_Reset()&&MR_Reset(&state);
 else if(n==3&&s[1]=='E'&&(s[2]=='1'||s[2]=='2')){
  ok=!state.armed&&!state.fault&&!wheel_stop_pending&&MP_ChassisStill(now)&&
   (!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)&&MP_EnableAxis((unsigned)(s[2]-'0'),now);
 }
 else if(n==2&&s[1]=='A'){
  state.cfg.ready_mask=MP_ReadyMask(now);
  if(!MP_Busy()&&MP_ChassisStill(now)&&(!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)){
   ok=MR_Arm(&state,now);if(ok){token++;if(!token)token++;}
  }
 }else if(n==20&&s[1]=='J'){
  uint32_t t,seq,a,e;
  if(hex(s+2,8,&t)&&hex(s+10,4,&seq)&&hex(s+14,1,&a)&&(s[15]=='+'||s[15]=='-')&&hex(s+16,4,&e)&&e<=1000&&t==token)
   ok=MR_Jog(&state,(uint16_t)seq,a,(int16_t)(s[15]=='-'?-(int)e:(int)e),now);
 }
 if(!ok&&state.armed)Mechanism_Stop();
 report(ok);return true;
}
bool Mechanism_AllowRaw(const CanFrame_t *f){
 /* PC raw motor control remains confined to the four wheels; no bypass to new axes. */
 if(!f->ext||f->rtr||(f->id&255u)||f->id<0x100u||f->id>0x400u||!f->dlc)return false;
 unsigned c=f->data[0];bool read=(f->dlc==2&&f->data[1]==0x6b&&(c==0x35||c==0x36||c==0x3c));
 bool stop=(f->dlc==4&&c==0xfe&&f->data[1]==0x98&&f->data[2]==0&&f->data[3]==0x6b);
 bool speed=(f->dlc==7&&c==0xf6&&f->data[1]<=1&&f->data[5]==0&&f->data[6]==0x6b);
 bool enable=(f->dlc==5&&c==0xf3&&f->data[1]==0xab&&f->data[2]<=1&&f->data[3]==0&&f->data[4]==0x6b);
 if(read||stop||(speed&&f->data[2]==0&&f->data[3]==0))return true;
 if(!speed&&!enable)return false;
 if(state.armed||state.fault||state.stop_pending_mask||wheel_stop_pending||MP_Busy()||MP_Fault())return false;
 if(speed){last_wheel_command=HAL_GetTick();wheel_command_seen=true;}
 return true;
}

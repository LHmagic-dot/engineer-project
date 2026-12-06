#include "mechanism_app.h"
#include "mechanism_remote.h"
#include "mechanism_parallel.h"
#include "mechanism_port.h"
#include "uart_io.h"
#include <stdio.h>
static PV_State parallel;
static MR_State state;static uint32_t token,last_wheel_command;static bool wheel_command_seen;
static bool wheel_stop_pending,fault_handled;
static uint32_t wheel_stop_started,wheel_stop_retry;
static bool hex(const char *p,unsigned n,uint32_t *value){
 uint32_t v=0;for(unsigned i=0;i<n;i++){unsigned d;char c=p[i];if(c>='0'&&c<='9')d=(unsigned)(c-'0');else if(c>='A'&&c<='F')d=(unsigned)(c-'A'+10);else return false;v=(v<<4)|d;}*value=v;return true;
}
static void report(bool ok){
 char out[160];uint8_t neg,pos;MP_Limits(&neg,&pos);
 (void)snprintf(out,sizeof out,"U,ok=%u,ready=%02X,armed=%u,fault=%u,axis=%u,token=%08lX,seq=%04X,neg=%02X,pos=%02X,busy=%u,hold=07,vec=07,va=%u,vs=%04X,vm=%02X\r",ok,MP_ReadyMask(HAL_GetTick()),state.armed,state.fault||MP_Fault(),state.active_axis,(unsigned long)token,state.last_sequence,neg,pos,MP_Busy(),parallel.armed,parallel.sequence,parallel.active);Uart1_Puts(out);
}
static void report_diagnostics(void){
 MP_Diagnostics d;MP_GetDiagnostics(&d,HAL_GetTick());
 char out[512];
 (void)snprintf(out,sizeof out,
  "UT,pf=%u,cf=%u,stop=%02X,z0=%u,z1=%u,sv=%02X,pv=%02X,s0=%d,s1=%d,st0=%lu,st1=%lu,"
  "pm0=%lu,pn0=%u,pt0=%lu,pm1=%lu,pn1=%u,pt1=%lu,"
  "ys=%u,yf=%u,yv=%u,yp=%ld,yvel=%ld,yt=%ld,yrx=%lu,"
  "yuv=%ld,ybus=%ld,yreg=%u,yraw=%lu,ypt=%lu,fr=%u,fa=%u,fs=%d,fc=%d,yfv=%ld,sm=%u,sc0=%d,sc1=%d,se0=%ld,se1=%ld,cr=%u,co=%u,cc=%u,ca=%lu,ct=%lu,iv=%u,ima=%u,it=%lu\r",
  (unsigned)d.port_fault,(unsigned)d.can2_fault,(unsigned)d.step_stopping,
  (unsigned)d.zero_samples[0],(unsigned)d.zero_samples[1],
  (unsigned)d.speed_valid,(unsigned)d.pos_valid,
  (int)d.speed_rpm10[0],(int)d.speed_rpm10[1],
  (unsigned long)d.speed_at[0],(unsigned long)d.speed_at[1],
  (unsigned long)d.pos_mag[0],(unsigned)d.pos_negative[0],(unsigned long)d.pos_at[0],
  (unsigned long)d.pos_mag[1],(unsigned)d.pos_negative[1],(unsigned long)d.pos_at[1],
  (unsigned)d.yaw_state,(unsigned)d.yaw_fault,(unsigned)d.yaw_have_feedback,
  (long)d.yaw_position_mrad,(long)d.yaw_velocity_mrad_s,(long)d.yaw_torque_mnm,
  (unsigned long)d.yaw_last_rx,(long)d.yaw_supply_uv_mv,(long)d.yaw_supply_mv,
  (unsigned)d.yaw_parameter_register,(unsigned long)d.yaw_parameter_bits,(unsigned long)d.yaw_parameter_at,d.fault_reason,d.fault_axis,d.fault_speed,d.fault_command,(long)d.yaw_fault_velocity_mrad_s,d.position_loop_mask,d.command_rpm10[0],d.command_rpm10[1],(long)d.position_error_mdeg[0],(long)d.position_error_mdeg[1],d.can_fault_code,d.can_fault_owner,d.can_fault_command,(unsigned long)d.can_fault_age,(unsigned long)d.can_fault_tick,
  (unsigned)d.extension_current_valid,(unsigned)d.extension_current_ma,(unsigned long)d.extension_current_at);
 Uart1_Puts(out);
}
void Mechanism_Init(void){MP_Init();MR_Config c={0,150,2000,MP_Output,0};MR_Init(&state,c);PV_Init(&parallel,MP_Output,0);}
void Mechanism_Stop(void){PV_Stop(&parallel,HAL_GetTick());MP_SetParallelMonitor(false);MR_Stop(&state,HAL_GetTick());MP_StopAll();}
void Mechanism_OnCan(const CanFrame_t *f){if((uint32_t)(HAL_GetTick()-f->received_ms)<300u)MP_OnCan(f,f->received_ms);}
void Mechanism_Service(void){
 uint32_t now=HAL_GetTick();MP_Service(now);uint8_t neg,pos;MP_Limits(&neg,&pos);
 if(parallel.armed){
  bool unsafe=!MP_ChassisStill(now)||MP_Fault();
  for(unsigned a=0;a<3;a++)if(parallel.active&(1u<<a))
   if((parallel.direction[a]<0&&(neg&(1u<<a)))||(parallel.direction[a]>0&&(pos&(1u<<a))))unsafe=true;
  if(unsafe){parallel.fault=true;PV_Stop(&parallel,now);}
 }
 PV_Poll(&parallel,now,MP_ReadyMask(now),MP_StoppedMask(now));
 if(parallel.fault){state.fault=true;MP_SetParallelMonitor(false);}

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
 /* UT is a read-only diagnostic view: distinct prefix, no state or motion change. */
 if(n==3&&s[1]=='M'&&s[2]=='?'){
  char out[40];(void)snprintf(out,sizeof out,"UM,state=%u\r",MP_GetModeWriteState());Uart1_Puts(out);return true;
 }
 if(n==3&&s[1]=='Z'&&s[2]=='?'){
  MP_CalibrationStatus d;MP_GetCalibration(&d,now);char out[220];
  (void)snprintf(out,sizeof out,"UZ,state=%u,active=%u,tx=%u,ack=%u,elapsed=%lu,quiet=%lu,health=%u,zero=%u,speed=%d,health_at=%lu,speed_at=%lu\r",
   d.state,d.active,d.tx_complete,d.ack,(unsigned long)d.elapsed_ms,(unsigned long)d.quiet_ms,d.health_flags,d.zero_samples,d.speed_rpm10,(unsigned long)d.health_at,(unsigned long)d.speed_at);
  Uart1_Puts(out);return true;
 }
 if(n==3&&s[1]=='I'&&s[2]=='?'){
  unsigned axis,opcode;uint8_t bytes[5];uint32_t at;char out[120];
  bool valid=MP_GetMotorInfo(&axis,&opcode,bytes,&at);
  (void)snprintf(out,sizeof out,"UI,axis=%u,opcode=%u,valid=%u,size=%u,at=%lu,hex=%02X%02X%02X%02X%02X\r",axis,opcode,valid,MP_GetMotorInfoSize(),(unsigned long)at,bytes[0],bytes[1],bytes[2],bytes[3],bytes[4]);
  Uart1_Puts(out);return true;
 }
 if(n==3&&(s[1]=='C'||s[1]=='D')&&s[2]=='?'){
  unsigned axis;uint32_t at;uint8_t bytes[35];bool valid=s[1]=='D'?MP_GetSystem(&axis,bytes,&at):MP_GetConfig(&axis,bytes,&at);char out[250],raw[71];
  static const char h[]="0123456789ABCDEF";for(unsigned j=0;j<35;j++){raw[2*j]=h[bytes[j]>>4];raw[2*j+1]=h[bytes[j]&15];}raw[70]=0;
  if(s[1]=='D'){
   (void)snprintf(out,sizeof out,"UD,axis=%u,valid=%u,at=%lu,hex=%s\r",axis,valid,(unsigned long)at,raw);
   Uart1_Puts(out);return true;
  }
  (void)snprintf(out,sizeof out,"UC,axis=%u,valid=%u,mode=%u,ustep=%u,interp=%u,open_ma=%u,max_ma=%u,max_rpm=%u,bw=%u,response=%u,at=%lu,hex=%s\r",axis,valid,bytes[3],bytes[8],bytes[9],(bytes[12]<<8)|bytes[13],(bytes[14]<<8)|bytes[15],(bytes[16]<<8)|bytes[17],(bytes[18]<<8)|bytes[19],bytes[23],(unsigned long)at,raw);Uart1_Puts(out);return true;
 }
 if(n==3&&s[1]=='Q'&&s[2]=='?'){
  unsigned axis;uint32_t values[4],at;bool valid=MP_GetPid(&axis,values,&at);char out[180];
  (void)snprintf(out,sizeof out,"UX,axis=%u,valid=%u,ptkp=%lu,pbkp=%lu,vkp=%lu,vki=%lu,at=%lu,ack=%u,gate=%u\r",axis,valid,(unsigned long)values[0],(unsigned long)values[1],(unsigned long)values[2],(unsigned long)values[3],(unsigned long)at,MP_GetPidWriteAck(),MP_GetPidReject());Uart1_Puts(out);return true;
 }
 if(n==2&&s[1]=='T'){report_diagnostics();return true;}
 if(n==2&&s[1]=='?')ok=true;
 else if(n==4&&s[1]=='K'&&(s[2]=='1'||s[2]=='2')&&s[3]=='0'){
  /* RAM-only two-preset experiment; raw parameter writes remain prohibited.
     U,ok=1 is queue admission only. PC must verify motor ACKs and PID readback. */
  ok=!parallel.armed&&!state.armed&&!state.fault&&!state.stop_pending_mask&&!wheel_stop_pending&&
   !MP_Busy()&&!MP_Fault()&&MP_ChassisStill(now)&&
   (!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)&&
   CanBridge_SetWheelKi((uint8_t)((s[2]-'0')*10));
 }
 else if(n==3&&s[1]=='P'&&s[2]>='2'&&s[2]<='5'){
  ok=!parallel.armed&&!state.armed&&!state.fault&&!state.stop_pending_mask&&!wheel_stop_pending&&
   !MP_Busy()&&!MP_Fault()&&MP_ChassisStill(now)&&
   (!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)&&
   CanBridge_SetWheelPidPreset((uint8_t)(s[2]-'0'));
 }
 else if(n==4&&s[1]=='P'&&s[2]=='5'&&s[3]=='S'){
  /* Explicit fixed-preset save after validated motor-feedback comparisons.
     Admission is not motor acknowledgement; the host must read back all four. */
  ok=!parallel.armed&&!state.armed&&!state.fault&&!state.stop_pending_mask&&!wheel_stop_pending&&
   !MP_Busy()&&!MP_Fault()&&MP_ChassisStill(now)&&
   (!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)&&
   CanBridge_SaveWheelPidPreset5();
 }
 else if(n==2&&s[1]=='S'){Mechanism_Stop();ok=true;}
 else if(n==2&&s[1]=='R')ok=!wheel_stop_pending&&MP_ChassisStill(now)&&MP_Reset()&&MR_Reset(&state)&&PV_Reset(&parallel);
 else if(n==5&&s[1]=='I'&&(s[4]=='1'||s[4]=='2')){
  uint32_t opcode;
  ok=hex(s+2,2,&opcode)&&!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_QueryMotorInfo((unsigned)(s[4]-'0'),opcode,now);
 }
 else if(n==3&&(s[1]=='O'||s[1]=='F')&&s[2]=='2')ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_SetExtendMode(s[1]=='F',now);
 else if(n==3&&s[1]=='Z'&&s[2]=='2')ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_StartCalibration(now);
 else if(n==3&&s[1]=='D'&&(s[2]=='1'||s[2]=='2'))ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_QuerySystem((unsigned)(s[2]-'0'),now);
 else if(n==3&&s[1]=='C'&&(s[2]=='1'||s[2]=='2'))ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_QueryConfig((unsigned)(s[2]-'0'),now);
 else if(n==3&&s[1]=='Q'&&s[2]=='0')ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_VerifyYawStopped(now);
 else if(n==4&&s[1]=='Q'&&s[2]=='2'&&(s[3]=='H'||s[3]=='B'||s[3]=='P'||s[3]=='F'))ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_SetExtendKi(s[3]=='F'?127:(s[3]=='P'?126:(s[3]=='H'?18:36)),now);
 else if(n==3&&s[1]=='Q'&&(s[2]=='1'||s[2]=='2'))ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_QueryPid((unsigned)(s[2]-'0'),now);
 else if(n==3&&s[1]=='E'&&(s[2]=='1'||s[2]=='2')){
  ok=!parallel.armed&&!state.armed&&!state.fault&&!wheel_stop_pending&&MP_ChassisStill(now)&&
   (!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)&&MP_EnableAxis((unsigned)(s[2]-'0'),now);
 }
 else if(n==2&&s[1]=='B'){
  if(!state.armed&&!state.fault&&!MP_Busy()&&!wheel_stop_pending&&MP_ChassisStill(now)&&
   (!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)){
   ok=PV_Arm(&parallel,now,MP_ReadyMask(now));
   if(ok){token++;if(!token)token++;MP_SetParallelMonitor(true);}
  }
 }else if(n==29&&s[1]=='V'){
  uint32_t t=0,seq=0,v[3]={0};int16_t values[3];bool valid=hex(s+2,8,&t)&&hex(s+10,4,&seq)&&t==token;
  for(unsigned a=0;a<3;a++){
   unsigned at=14+5*a;valid=valid&&(s[at]=='+'||s[at]=='-')&&hex(s+at+1,4,&v[a])&&v[a]<=250;
   values[a]=valid?(int16_t)(s[at]=='-'?-(int)v[a]:(int)v[a]):0;
  }
  if(valid)ok=PV_Command(&parallel,(uint16_t)seq,values,now);
 }
 else if(n==2&&s[1]=='A'&&!parallel.armed){
  state.cfg.ready_mask=MP_ReadyMask(now);
  if(!MP_Busy()&&MP_ChassisStill(now)&&(!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)){
   ok=MR_Arm(&state,now);if(ok){token++;if(!token)token++;}
  }
 }else if(n==20&&!parallel.armed&&(s[1]=='J'||s[1]=='H')){
  uint32_t t,seq,a,e;
  if(hex(s+2,8,&t)&&hex(s+10,4,&seq)&&hex(s+14,1,&a)&&(s[15]=='+'||s[15]=='-')&&hex(s+16,4,&e)&&e<=1000&&t==token)
   ok=(s[1]=='H'?MR_Hold:MR_Jog)(&state,(uint16_t)seq,a,(int16_t)(s[15]=='-'?-(int)e:(int)e),now);
 }
 if(!ok&&(state.armed||parallel.armed))Mechanism_Stop();
 report(ok);return true;
}
bool Mechanism_AllowRaw(const CanFrame_t *f){
 /* PC raw motor control remains confined to the four wheels; no bypass to new axes. */
 if(!f->ext||f->rtr||(f->id&255u)||f->id<0x100u||f->id>0x400u||!f->dlc)return false;
 unsigned c=f->data[0];bool read=(f->dlc==2&&f->data[1]==0x6b&&(c==0x1f||c==0x21||c==0x24||c==0x35||c==0x36||c==0x3c));
 /* X42S read-only queries (manual V1.0.5 p67/68/83/84): 1F 6B version, 21 6B Emm PID,
    24 6B bus voltage; plus 35/36/3C status reads. No parameter writes.
    X42S volatile 500 ms communication timeout only: 68 38 00 00 00 01 F4 6B.
    Save-to-flash, 0 ms disable and every other payload stay rejected. */
 bool heartbeat=(f->dlc==8&&c==0x68&&f->data[1]==0x38&&f->data[2]==0&&f->data[3]==0&&f->data[4]==0&&f->data[5]==1&&f->data[6]==0xF4&&f->data[7]==0x6b);
 bool stop=(f->dlc==4&&c==0xfe&&f->data[1]==0x98&&f->data[2]==0&&f->data[3]==0x6b);
 bool speed=(f->dlc==7&&c==0xf6&&f->data[1]<=1&&f->data[5]==0&&f->data[6]==0x6b);
 bool enable=(f->dlc==5&&c==0xf3&&f->data[1]==0xab&&f->data[2]<=1&&f->data[3]==0&&f->data[4]==0x6b);
 if(read||heartbeat||stop||(speed&&f->data[2]==0&&f->data[3]==0))return true;
 if(!speed&&!enable)return false;
 if(parallel.armed||state.armed||state.fault||state.stop_pending_mask||wheel_stop_pending||MP_Busy()||MP_Fault())return false;
 if(speed){last_wheel_command=HAL_GetTick();wheel_command_seen=true;}
 return true;
}

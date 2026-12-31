#include "mechanism_app.h"
#if defined(RC_EN1_OPS) && RC_EN1_OPS
#include "ops.h"
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
#include "lift_trace.h"
#endif
#endif
#include "mechanism_remote.h"
#include "mechanism_parallel.h"
#include "mechanism_port.h"
#include "uart_io.h"
#include <stdio.h>
#include <string.h>
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"
#ifndef RC_EXTEND_HOST_TRACKING_ENABLED
#define RC_EXTEND_HOST_TRACKING_ENABLED 1
#endif
#ifndef RC_YAW_COMMISSIONING
#define RC_YAW_COMMISSIONING 0
#endif
static uint32_t trial_session_run;
static bool compact_acks;
/* Only the production velocity profile exposes UBD. Retain ownership through
 * the controlled stop, otherwise US during driving would trip CHASSIS_FEEDBACK. */
#define LINK_SUPPORTED (RC_YAW_HIGH_SPEED_OPERATION && !RC_YAW_COMMISSIONING && !RC_YAW_HIGH_SPEED_TRIAL)
#define JOG_HOLD_SUPPORTED (LINK_SUPPORTED && RC_YAW_TELEOP_VELOCITY)
#ifndef RC_YAW_TELEOP_VELOCITY
#define RC_YAW_TELEOP_VELOCITY 0
#endif
static bool linked,hold_session;
static bool chassis_ok(uint32_t now){
 return linked ? MP_ChassisLinked(now) : MP_ChassisStill(now);
}
static PV_State parallel;
static MR_State state;static uint32_t token,last_wheel_command;static bool wheel_command_seen;
static bool wheel_stop_pending,fault_handled;
static uint32_t wheel_stop_started,wheel_stop_retry;
/* Diagnostics do not participate in motion admission. Preserve the first cause
 * until a fully successful UR, even if stop retries produce secondary faults. */
static bool app_fault_recorded;static const char *app_fault_source="NONE",*app_fault_reason="NONE";
static uint8_t app_fault_axis=255;static uint32_t app_fault_at;
static MP_ChassisIssue first_chassis;
static void clear_fault_diagnostic(void){first_chassis=(MP_ChassisIssue){0};app_fault_recorded=false;app_fault_source=app_fault_reason="NONE";app_fault_axis=255;app_fault_at=0;}
static void record_fault(const char *source,const char *reason,unsigned axis,uint32_t now){
 if(!app_fault_recorded){app_fault_recorded=true;app_fault_source=source;app_fault_reason=reason;app_fault_axis=(uint8_t)axis;app_fault_at=now;}
}
static void record_chassis_fault(unsigned axis,uint32_t now){
 if(!app_fault_recorded){
  first_chassis=MP_LastChassisIssue();
  record_fault("APP","CHASSIS_FEEDBACK",axis,now);
 }
}
static void record_module_faults(void){
 if(parallel.fault_reason!=PV_FAULT_NONE)record_fault("PV",PV_FaultName(parallel.fault_reason),parallel.fault_axis,parallel.fault_at);
 if(state.fault_reason!=MR_FAULT_NONE)record_fault("MR",MR_FaultName(state.fault_reason),state.fault_axis,state.fault_at);
}
static void report_fault_diagnostic(void){
 char out[320];
 (void)snprintf(out,sizeof out,"UF,source=%s,reason=%s,axis=%u,at=%lu,mr=%s,ma=%u,mt=%lu,pv=%s,pa=%u,pt=%lu,why=%s,wheel=%u,rpm=%u,age=%lu\r",
  app_fault_source,app_fault_reason,(unsigned)app_fault_axis,(unsigned long)app_fault_at,
  MR_FaultName(state.fault_reason),(unsigned)state.fault_axis,(unsigned long)state.fault_at,
  PV_FaultName(parallel.fault_reason),(unsigned)parallel.fault_axis,(unsigned long)parallel.fault_at,
  first_chassis.why?first_chassis.why:"NONE",first_chassis.wheel,first_chassis.rpm,(unsigned long)first_chassis.age);
 Uart1_Puts(out);
}
static bool hex(const char *p,unsigned n,uint32_t *value){
 uint32_t v=0;for(unsigned i=0;i<n;i++){unsigned d;char c=p[i];if(c>='0'&&c<='9')d=(unsigned)(c-'0');else if(c>='A'&&c<='F')d=(unsigned)(c-'A'+10);else return false;v=(v<<4)|d;}*value=v;return true;
}
static void report_yaw_trace(const char *s,unsigned n){
 uint32_t index=0;bool metadata=n==3&&s[2]=='?';char out[320];
 if(!metadata&&!(n==4&&hex(s+2,2,&index))){Uart1_Puts("UY,ok=0,reason=COMMAND\r");return;}
 MP_YawTraceInfo info;
 if(state.armed||parallel.armed||state.stop_pending_mask||wheel_stop_pending||!MP_GetYawTraceInfo(&info)){
  Uart1_Puts("UY,ok=0,reason=RUNNING\r");return;
 }
 if(metadata){
  (void)snprintf(out,sizeof out,"UY,ok=1,session=%lu,count=%u,total=%lu,trigger=%u,ti=%u,tt=%lu,post=%u,frozen=%u,reason=%u,peak=%ld\r",
   (unsigned long)info.session,(unsigned)info.count,(unsigned long)info.total,(unsigned)info.triggered,
   (unsigned)info.trigger_index,(unsigned long)info.trigger_at,(unsigned)info.post_left,(unsigned)info.frozen,(unsigned)info.reason,(long)info.peak_velocity_urad_s);
 }else{
  MP_YawTraceEntry e;
  if(index>=MP_YAW_TRACE_CAPACITY||!MP_GetYawTraceEntry(index,&e)){Uart1_Puts("UY,ok=0,reason=RANGE\r");return;}
  (void)snprintf(out,sizeof out,"UY,ok=1,i=%02X,t=%lu,p=%ld,v=%ld,tau=%ld,ref=%ld,cmd=%ld,txt=%lu,txv=%u,status=%u,id=%03X,tx=%02X%02X%02X%02X%02X%02X%02X%02X\r",
   (unsigned)index,(unsigned long)e.at,(long)e.position_urad,(long)e.velocity_urad_s,(long)e.torque_unm,
   (long)e.target_urad,(long)e.command_urad_s,(unsigned long)e.tx_at,(unsigned)e.tx_valid,(unsigned)e.status,(unsigned)e.tx_id,
   e.tx[0],e.tx[1],e.tx[2],e.tx[3],e.tx[4],e.tx[5],e.tx[6],e.tx[7]);
 }
 /* One bounded reply through the existing nonblocking UART TX ring. */
 Uart1_Puts(out);
}
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
#if JOG_HOLD_SUPPORTED
#define EN1_STATUS ",vp=1,sr=1,js=%u,zw=%u"
#else
#define EN1_STATUS ",vp=1"
#endif
#else
#define EN1_STATUS ""
#endif
static void report(bool ok){
 char out[272];uint8_t neg,pos;MP_Limits(&neg,&pos);
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL && JOG_HOLD_SUPPORTED
 /* Distinguish an accepted request from a drive waiting for proof.
  * Reuse U status; no additional CAN poll, UART request or motion. */
 MP_YawPointStatus jog;MP_GetYawPointStatus(&jog,HAL_GetTick());
 unsigned waiting=0;
 if(parallel.armed)for(unsigned i=0;i<3;i++)if(parallel.phase[i]==2)waiting|=1u<<i;
#endif
 (void)snprintf(out,sizeof out,"U,ok=%u,ready=%02X,armed=%u,fault=%u,axis=%u,token=%08lX,seq=%04X,neg=%02X,pos=%02X,busy=%u,hold=07,vec=07,va=%u,vs=%04X,vm=%02X,xhost=%u,yprobe=%u,yctrl=%u,ymax=%u,uack=1,mix=%u,vd=%u,jh=%u" EN1_STATUS "\r",ok,MP_ReadyMask(HAL_GetTick()),state.armed,state.fault||MP_Fault(),state.active_axis,(unsigned long)token,state.last_sequence,neg,pos,MP_Busy(),parallel.armed,parallel.sequence,parallel.active,(unsigned)RC_EXTEND_HOST_TRACKING_ENABLED,(unsigned)RC_YAW_COMMISSIONING,(unsigned)MP_YawControlMode(),(unsigned)MR_YAW_MAX_EFFORT,(unsigned)LINK_SUPPORTED,(unsigned)(linked&&parallel.armed),JOG_HOLD_SUPPORTED?(MP_JogHolding()?2u:1u):0u
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL && JOG_HOLD_SUPPORTED
 ,(unsigned)jog.state,waiting
#endif
 );Uart1_Puts(out);
}
static void report_diagnostics(void){
 MP_Diagnostics d;MP_GetDiagnostics(&d,HAL_GetTick());
 char out[768];
 (void)snprintf(out,sizeof out,
  "UT,pf=%u,cf=%u,stop=%02X,z0=%u,z1=%u,sv=%02X,pv=%02X,s0=%d,s1=%d,st0=%lu,st1=%lu,"
  "pm0=%lu,pn0=%u,pt0=%lu,pm1=%lu,pn1=%u,pt1=%lu,"
  "ys=%u,yf=%u,yv=%u,yp=%ld,yvel=%ld,yt=%ld,yrx=%lu,"
  "yuv=%ld,ybus=%ld,yreg=%u,yraw=%lu,ypt=%lu,fr=%u,fa=%u,fs=%d,fc=%d,yfv=%ld,sm=%u,sc0=%d,sc1=%d,se0=%ld,se1=%ld,cr=%u,co=%u,cc=%u,ca=%lu,ct=%lu,iv=%u,ima=%u,it=%lu,ov=%u,os1=%d,ot1=%lu,yref=%ld,ycmd=%ld,yerr=%ld,ypeak=%ld,yprobe=%u,ymode=%u,ymv=%u,yrefu=%ld,yerru=%ld,yhold=%ld,yoff=%ld,yholding=%u,yarrived=%u\r",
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
  (unsigned)d.extension_current_valid,(unsigned)d.extension_current_ma,(unsigned long)d.extension_current_at,(unsigned)d.extension_speed_observed_valid,(int)d.extension_speed_observed_rpm10,(unsigned long)d.extension_speed_observed_at,
  (long)d.yaw_target_mrad,(long)d.yaw_command_mrad_s,(long)d.yaw_error_mrad,(long)d.yaw_peak_urad_s,(unsigned)RC_YAW_COMMISSIONING,(unsigned)d.yaw_mode,(unsigned)d.yaw_mode_verified,(long)d.yaw_target_urad,(long)d.yaw_error_urad,(long)d.yaw_hold_error_urad,(long)d.yaw_off_error_urad,(unsigned)d.yaw_holding,(unsigned)d.yaw_arrived);
 Uart1_Puts(out);
}
static uint32_t native_bits(float value){uint32_t bits;memcpy(&bits,&value,sizeof bits);return bits;}
static void report_yaw_native(void){
 MP_Diagnostics d;MP_GetDiagnostics(&d,HAL_GetTick());char out[512];
 /* Floats as IEEE754 bits avoid loss of tiny ACC values and integer overflow. */
 (void)snprintf(out,sizeof out,"UN,mode=%u,verified=%u,gr=%08lX,acc=%08lX,dec=%08lX,max=%08lX,skp=%08lX,ski=%08lX,pkp=%08lX,pki=%08lX,damp=%08lX,bw=%08lX,brake=%lu,budget=%lu,pending=%lu,trial=%lu,limit=%lu,active=%u,run_at=%lu,enable_at=%lu,now=%lu,dwell=%u,stop_at=%lu,vcap=%08lX,rawcap=%08lX,legcap=%08lX,positioning=%u,point=%u,delta=%ld,delay=%lu,remote=%u,holding=%u,arrived=%u,tol=%08lX\r",
  d.yaw_mode,d.yaw_mode_verified,(unsigned long)native_bits(d.yaw_gear_ratio),
  (unsigned long)native_bits(d.yaw_native_accel),(unsigned long)native_bits(d.yaw_native_decel),(unsigned long)native_bits(d.yaw_native_max_speed),
  (unsigned long)native_bits(d.yaw_speed_kp),(unsigned long)native_bits(d.yaw_speed_ki),(unsigned long)native_bits(d.yaw_position_kp),(unsigned long)native_bits(d.yaw_position_ki),
  (unsigned long)native_bits(d.yaw_damping),(unsigned long)native_bits(d.yaw_filter_bw),
  (unsigned long)d.yaw_stop_duration_ms,(unsigned long)d.yaw_stop_budget_ms,
  (unsigned long)d.yaw_trial_pending_ms,(unsigned long)d.yaw_trial_run_ms,(unsigned long)d.yaw_trial_limit_ms,(unsigned)d.yaw_trial_window_active,
  (unsigned long)d.yaw_run_at,(unsigned long)d.yaw_enabled_at,(unsigned long)HAL_GetTick(),(unsigned)d.yaw_trial_dwell_complete,(unsigned long)d.yaw_trial_stop_at,(unsigned long)native_bits(d.yaw_command_limit),(unsigned long)native_bits(d.yaw_raw_speed_limit),(unsigned long)native_bits(d.yaw_trial_travel_limit),(unsigned)d.yaw_positioning,(unsigned)d.yaw_point,(long)d.yaw_point_delta_urad,(unsigned long)d.yaw_point_delay_ms,(unsigned)d.yaw_remote,(unsigned)d.yaw_holding,(unsigned)d.yaw_arrived,(unsigned long)native_bits(d.yaw_settle_tolerance));
 Uart1_Puts(out);
}
void Mechanism_Init(void){linked=hold_session=false;compact_acks=false;trial_session_run=0;MP_Init();MR_Config c={0,150,2000,MP_Output,0};MR_Init(&state,c);PV_Init(&parallel,MP_Output,0);clear_fault_diagnostic();}
void Mechanism_Stop(void){compact_acks=false;trial_session_run=0;PV_Stop(&parallel,HAL_GetTick());MP_SetParallelMonitor(false);MR_Stop(&state,HAL_GetTick());MP_StopAll();}
void Mechanism_OnCan(const CanFrame_t *f){if((uint32_t)(HAL_GetTick()-f->received_ms)<300u)MP_OnCan(f,f->received_ms);}
void Mechanism_Service(void){
 uint32_t now=HAL_GetTick();record_module_faults();MP_Service(now);uint8_t neg,pos;MP_Limits(&neg,&pos);
 if(MP_Fault())record_fault("APP","PORT_FAULT",255,now);
 if(!parallel.armed&&!parallel.pending_stop&&!MP_Busy())linked=false;
 if(parallel.armed){
  bool chassis_unsafe=!chassis_ok(now),port_unsafe=MP_Fault();
  bool unsafe=chassis_unsafe||port_unsafe;
  if(chassis_unsafe)record_chassis_fault(255,now);
  if(port_unsafe)record_fault("APP","PORT_FAULT",255,now);
  for(unsigned a=0;a<3;a++)if(parallel.active&(1u<<a))
   if((parallel.direction[a]<0&&(neg&(1u<<a)))||(parallel.direction[a]>0&&(pos&(1u<<a)))){
    record_fault("APP",parallel.direction[a]<0?"NEGATIVE_LIMIT":"POSITIVE_LIMIT",a,now);unsafe=true;
   }
  if(unsafe){parallel.fault=true;PV_Stop(&parallel,now);}
 }
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL && JOG_HOLD_SUPPORTED
 parallel.linked_jog=parallel.armed&&hold_session;
 parallel.yaw_holding=parallel.linked_jog&&MP_JogHolding();
#endif
 PV_Poll(&parallel,now,MP_ReadyMask(now),MP_StoppedMask(now));
 record_module_faults();
 if(parallel.fault){state.fault=true;MP_SetParallelMonitor(false);}

 if(state.armed||MP_Busy()){
  bool chassis_unsafe=!chassis_ok(now);
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
  if(chassis_unsafe&&!state.armed&&state.active_axis==255&&!state.stop_pending_mask&&
     !parallel.armed&&!parallel.active&&!parallel.pending_stop&&!linked&&!wheel_stop_pending&&
     MP_ColdReadClosing())chassis_unsafe=false;
#endif
  if(chassis_unsafe||MP_Fault()||(state.active_axis<6 && !(MP_ReadyMask(now)&(1u<<state.active_axis)))){
   if(chassis_unsafe)record_chassis_fault(state.active_axis,now);
   else record_fault("APP",MP_Fault()?"PORT_FAULT":"NOT_READY",state.active_axis,now);
   state.fault=true;MR_Stop(&state,now);
  }
 }
 MR_Poll(&state,now,neg,pos);
 record_module_faults();
 if(!state.fault)fault_handled=false;
 if(state.fault&&!fault_handled){fault_handled=true;wheel_stop_pending=true;wheel_stop_started=now;wheel_stop_retry=now-50u;MP_StopAll();}
 if(wheel_stop_pending){
  if((uint32_t)(now-wheel_stop_started)>=100u && MP_ChassisStoppedSince(now,wheel_stop_started))wheel_stop_pending=false;
  else if((uint32_t)(now-wheel_stop_retry)>=50u){wheel_stop_retry=now;(void)CanBridge_PriorityStopWheels();}
 }
}
#if defined(RC_EN1_OPS) && RC_EN1_OPS
/* Compact bench telemetry replaces a >450-byte UT response on a 115200 link.
 * Uses the existing rate-limited 0x35/0x36 queries only. Never grants motion,
 * invokes service, refreshes a lease or clears any state on the caller's behalf.
 * First return value is nonzero for faults OR mechanism ownership. A changing
 * nonzero-speed counter catches samples between adjacent host snapshots. */
static void report_observation(uint32_t query){
 uint32_t t=HAL_GetTick();
 MP_Diagnostics d;MP_GetDiagnostics(&d,t);
 unsigned unsafe=state.armed||parallel.armed||state.fault||state.stop_pending_mask||
   wheel_stop_pending||d.port_fault||d.can2_fault||d.step_stopping||d.yaw_fault||
   d.fault_reason||d.can_fault_code||d.yaw_command_mrad_s||d.yaw_holding||
   d.yaw_trial_window_active||d.command_rpm10[0]||d.command_rpm10[1]||MP_Busy();
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
 MP_LiftTracePoll(t);
 unsafe|=MP_LiftTraceUnsafe();
#endif
 char out[224];
 int n=snprintf(out,sizeof out,"UO,%04X,%lu,%u,%u,%u,%lu,%d,%lu,%u,%lu,%lu,%d,%lu,%u,%lu,%lu,%u,%u,%ld,%ld,%lu",
   (unsigned)query,(unsigned long)t,unsafe,(unsigned)d.speed_valid,(unsigned)d.pos_valid,
   (unsigned long)d.moving_samples,
   (int)d.speed_rpm10[0],(unsigned long)d.speed_at[0],(unsigned)d.pos_negative[0],
   (unsigned long)d.pos_mag[0],(unsigned long)d.pos_at[0],
   (int)d.speed_rpm10[1],(unsigned long)d.speed_at[1],(unsigned)d.pos_negative[1],
   (unsigned long)d.pos_mag[1],(unsigned long)d.pos_at[1],
   (unsigned)d.yaw_state,(unsigned)d.yaw_have_feedback,(long)d.yaw_position_mrad,
   (long)d.yaw_velocity_mrad_s,(unsigned long)d.yaw_last_rx);
 if(n<=0||(unsigned)n>sizeof out-7u)return;
 unsigned crc=Ops_Crc16((const uint8_t*)out,(unsigned)n);
 if(snprintf(out+n,7,",%04X\r",crc)==6)Uart1_Puts(out);
}
#endif
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
static bool lift_request(const char *s,unsigned n){
 uint32_t now=HAL_GetTick();
 bool ok=false;
 if(n==3&&!memcmp(s,"UL?",3))ok=true;
 else if(n==4&&!memcmp(s,"ULOG",4))
  ok=!state.armed&&!parallel.armed&&!state.fault&&!parallel.fault&&!state.stop_pending_mask&&
     !parallel.pending_stop&&!wheel_stop_pending&&MP_LiftTraceStart(now);
 else if(n==5&&!memcmp(s,"ULEND",5)){
  if(!state.armed&&!parallel.armed&&MP_ChassisStill(now)&&!CanBridge_RecentWheelMask(now)){
   MP_LiftTraceEnd(now);ok=true;
  }
 }else{Uart1_Puts("UL,ERR\r");return true;}
 const LT_Info *v=MP_LiftTraceInfo();
 char out[220];
 int len=snprintf(out,sizeof out,"UL,ok=%u,id=%lu,run=%lu,why=%lu,total=%lu,event=%lu,tx=%lu,rx=%lu,esr=%08lX,at=%lu",
  (unsigned)ok,(unsigned long)v->id,(unsigned long)v->active,(unsigned long)v->reason,
  (unsigned long)v->total,(unsigned long)v->trigger,(unsigned long)v->requested,(unsigned long)v->received,
  (unsigned long)v->esr,(unsigned long)now);
 if(len>0&&(unsigned)len<=sizeof out-7u){
  unsigned crc=Ops_Crc16((const uint8_t*)out,(unsigned)len);
  if(snprintf(out+len,7,",%04X\r",crc)==6)Uart1_Puts(out);
 }
 return true;
}
#endif
bool Mechanism_Command(const char *s,unsigned n){
 if(!n||s[0]!='U')return false;
#if defined(RC_EN1_OPS) && RC_EN1_OPS
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
 if(n>=2&&s[1]=='L')return lift_request(s,n);
#endif
 /* UO2 remains the existing mode command. This longer prefix is disjoint. */
 if(n>=3&&s[1]=='O'&&s[2]=='?'){
  uint32_t query;
  if(n==7&&hex(s+3,4,&query))report_observation(query);
  else Uart1_Puts("UO,ERR\r");
  return true;
 }
#endif
 /* A read/rejected read must neither service nor cancel the motion session. */
 if(n>=2&&s[1]=='Y'){report_yaw_trace(s,n);return true;}
 if(n==2&&s[1]=='P'){
  MP_YawPointStatus d;MP_GetYawPointStatus(&d,HAL_GetTick());char out[160];
  (void)snprintf(out,sizeof out,"UP,s=%u,f=%u,valid=%u,h=%u,a=%u,g=%ld,e=%ld,v=%ld,t=%lu\r",
   (unsigned)d.state,(unsigned)d.fault,(unsigned)d.valid,(unsigned)d.holding,(unsigned)d.arrived,
   (long)d.goal_urad,(long)d.error_urad,(long)d.velocity_mrad_s,(unsigned long)d.feedback_at);
  Uart1_Puts(out);return true;
 }
 uint32_t now=HAL_GetTick();bool ok=false;
 /* Hard emergency preempts service so no pending motion is dispatched first. */
 if(n==2&&s[1]=='X'){
  record_fault("APP","EMERGENCY",255,now);MP_EmergencyStop(now);Mechanism_Stop();report(true);return true;
 }
 Mechanism_Service();
 if(n==3&&s[1]=='F'&&s[2]=='?'){report_fault_diagnostic();return true;}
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
 if(n>=3&&s[1]=='N'&&s[2]=='R'){
  uint32_t reg_value=0,raw=0,at=0;uint8_t reg=0;bool admitted=false,valid=false;
  if(n==5&&hex(s+3,2,&reg_value)&&!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending)
   admitted=MP_QueryYawReadback((uint8_t)reg_value,now);
  if(n==4&&s[3]=='?')valid=MP_GetYawReadback(&reg,&raw,&at,now);
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
  /* The admission time and sample time share the same wrapping MCU clock. */
  if(admitted&&reg_value==0x3c){reg=0x3c;at=now;}
#endif
  char out[112];(void)snprintf(out,sizeof out,"UNR,ok=%u,valid=%u,reg=%u,raw=%08lX,at=%lu\r",
   admitted||(n==4&&s[3]=='?'),valid,reg,(unsigned long)raw,(unsigned long)at);Uart1_Puts(out);return true;
 }
 if(n>=3&&s[1]=='W'&&(s[2]=='P'||s[2]=='H')){
  uint32_t magnitude=0;int32_t delta=0;bool admitted=false;
  if(n==8&&(s[3]=='+'||s[3]=='-')&&hex(s+4,4,&magnitude)&&magnitude>0&&magnitude<=250&&
    !state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending){
   delta=(s[3]=='-'?-1:1)*(int32_t)magnitude;admitted=(s[2]=='H'?MP_SetYawPointHold:MP_SetYawPointTrial)((float)delta*.001f,now);
  }
  char out[100];(void)snprintf(out,sizeof out,"UW%c,ok=%u,delta=%ld,run=%lu,limit=%lu\r",s[2],admitted,(long)delta,
   (unsigned long)(admitted?MP_YawTrialPendingMs(now):0),(unsigned long)MP_YawTrialLimit());Uart1_Puts(out);return true;
 }
 if(n>=2&&s[1]=='W'){
  uint32_t duration=0;bool admitted=n==6&&hex(s+2,4,&duration)&&(MP_YawRequiredTrialRun()?duration==MP_YawRequiredTrialRun():(duration==250||duration==500))&&
   !state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_SetYawTrial(duration,now);
  char out[88];(void)snprintf(out,sizeof out,"UW,ok=%u,run=%lu,limit=%lu\r",admitted,(unsigned long)duration,(unsigned long)MP_YawTrialLimit());
  Uart1_Puts(out);return true;
 }
 if(n==3&&s[1]=='N'&&s[2]=='?'){report_yaw_native();return true;}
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
 else if(n==2&&s[1]=='R'){
  /* Reject an active reset before mutating the port. Only an explicit UR
   * after a pure lease expiry or a healthy idle UR can retain both axes. */
  bool idle=state.valid&&!state.armed&&state.active_axis==255&&!state.stop_pending_mask&&
            !parallel.armed&&!parallel.active&&!parallel.pending_stop&&!wheel_stop_pending;
  bool expired=app_fault_recorded&&!strcmp(app_fault_reason,"COMMAND_TIMEOUT")&&
     ((state.fault_reason==MR_COMMAND_TIMEOUT&&parallel.fault_reason==PV_FAULT_NONE)||
      (parallel.fault_reason==PV_COMMAND_TIMEOUT&&state.fault_reason==MR_FAULT_NONE));
  bool healthy=!app_fault_recorded&&!state.fault&&!parallel.fault&&!MP_Fault();
  bool keep=idle&&(expired||healthy)&&MP_CanKeepPreparation(now,expired?app_fault_at:now-300u);
  ok=idle&&MP_ChassisStill(now)&&(keep||MP_Reset())&&MR_Reset(&state)&&PV_Reset(&parallel);
  if(ok)clear_fault_diagnostic();
 }
 else if(n==5&&s[1]=='I'&&(s[4]=='1'||s[4]=='2')){
  uint32_t opcode;
  ok=hex(s+2,2,&opcode)&&!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_QueryMotorInfo((unsigned)(s[4]-'0'),opcode,now);
 }
 else if(n==3&&s[1]=='O'&&s[2]=='2')ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_SetExtendMode(false,now);
 else if(n==3&&s[1]=='D'&&(s[2]=='1'||s[2]=='2'))ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_QuerySystem((unsigned)(s[2]-'0'),now);
 else if(n==3&&s[1]=='C'&&(s[2]=='1'||s[2]=='2'))ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_QueryConfig((unsigned)(s[2]-'0'),now);
 else if(n==3&&s[1]=='Q'&&s[2]=='0')ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_VerifyYawStopped(now);
 else if(n==3&&s[1]=='Q'&&(s[2]=='1'||s[2]=='2'))ok=!state.armed&&!parallel.armed&&!state.fault&&!wheel_stop_pending&&MP_QueryPid((unsigned)(s[2]-'0'),now);
 else if(n==3&&s[1]=='E'&&(s[2]=='1'||s[2]=='2')){
  ok=!parallel.armed&&!state.armed&&!state.fault&&!wheel_stop_pending&&MP_ChassisStill(now)&&
   (!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)&&MP_EnableAxis((unsigned)(s[2]-'0'),now);
 }
 else if((n==2||(n==3&&(s[2]=='C'||s[2]=='D'||(s[2]=='H'&&JOG_HOLD_SUPPORTED))))&&s[1]=='B'){
  bool hold=n==3&&s[2]=='H';bool drive=hold||(n==3&&s[2]=='D');
  bool chassis=drive ? LINK_SUPPORTED&&MP_ChassisLinked(now) :
   MP_ChassisStill(now)&&(!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u);
  if(chassis&&!RC_YAW_HIGH_SPEED_TRIAL&&!state.armed&&!state.fault&&!state.stop_pending_mask&&
     !MP_Fault()&&!MP_Busy()&&!wheel_stop_pending&&!MP_YawTrialPendingMs(now)){
   ok=PV_Arm(&parallel,now,MP_ReadyMask(now));
   if(ok){hold_session=hold;linked=drive;compact_acks=n==3;token++;if(!token)token++;MP_SetParallelMonitor(true);}
  }
 }
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL && JOG_HOLD_SUPPORTED
 else if(n==17&&s[1]=='S'&&s[2]=='M'){
  /* Stop-only mask plus its complement, bound to the current UBH vector.
   * Do not reply with UK,V or renew either of the command leases. */
  uint32_t t,seq,mask,inverse;
  if(hold_session&&linked&&!state.fault&&!MP_Fault()&&hex(s+3,8,&t)&&t==token&&
     hex(s+11,4,&seq)&&hex(s+15,1,&mask)&&hex(s+16,1,&inverse)&&(mask^inverse)==15u&&
     PV_ReleaseAxes(&parallel,(uint16_t)seq,(uint8_t)mask,now)){
   Uart1_Puts("USM,ok=1\r");return true;
  }
 }
#endif
 else if(n==29&&s[1]=='V'){
  uint32_t t=0,seq=0,v[3]={0};int16_t values[3];bool valid=hex(s+2,8,&t)&&hex(s+10,4,&seq)&&t==token;
  for(unsigned a=0;a<3;a++){
   unsigned at=14+5*a;valid=valid&&(s[at]=='+'||s[at]=='-')&&hex(s+at+1,4,&v[a])&&v[a]<=(a==MR_YAW?MR_YAW_MAX_EFFORT:250u);
   values[a]=valid?(int16_t)(s[at]=='-'?-(int)v[a]:(int)v[a]):0;
  }
  if(valid)ok=PV_Command(&parallel,(uint16_t)seq,values,now);
  if(ok&&hold_session)MP_SetJogLease(true,now);
 }
 else if((n==2||(n==3&&(s[2]=='W'||s[2]=='C'))||(n==4&&s[2]=='W'&&s[3]=='C'))&&s[1]=='A'&&!parallel.armed){
  bool require_trial=n>=3&&s[2]=='W';uint32_t pending=MP_YawTrialPendingMs(now);
  state.cfg.ready_mask=MP_ReadyMask(now);
  if((!RC_YAW_HIGH_SPEED_TRIAL||require_trial)&&(require_trial?pending!=0:pending==0)&&!MP_Busy()&&MP_ChassisStill(now)&&(!wheel_command_seen||(uint32_t)(now-last_wheel_command)>=300u)){
   ok=MR_Arm(&state,now);if(ok){compact_acks=s[n-1]=='C';trial_session_run=require_trial?pending:0;token++;if(!token)token++;}
  }
 }else if(n==20&&!parallel.armed&&(s[1]=='J'||s[1]=='H')){
  uint32_t t,seq,a,e;
  if(hex(s+2,8,&t)&&hex(s+10,4,&seq)&&hex(s+14,1,&a)&&(s[15]=='+'||s[15]=='-')&&hex(s+16,4,&e)&&e<=(a==MR_YAW?MR_YAW_MAX_EFFORT:1000u)&&t==token&&
     (!trial_session_run||(a==MR_YAW&&MP_YawTrialIntentValid(trial_session_run))))
   ok=(s[1]=='H'?MR_Hold:MR_Jog)(&state,(uint16_t)seq,a,(int16_t)(s[15]=='-'?-(int)e:(int)e),now);
 }
 if(!ok&&(state.armed||parallel.armed))Mechanism_Stop();
 record_module_faults();
 if(ok&&compact_acks&&((n==20&&(s[1]=='H'||s[1]=='J')&&state.armed)||(n==29&&s[1]=='V'&&parallel.armed))){
  char out[40];(void)snprintf(out,sizeof out,"UK,%c,%08lX,%04X\r",s[1],(unsigned long)token,s[1]=='V'?parallel.sequence:state.last_sequence);Uart1_Puts(out);
 }else report(ok);return true;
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
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
 /* The chassis bridge is independent of CAN2. Refuse a new run even when
  * the observation failed before the first trace could be armed. */
 if((speed||(enable&&f->data[2]))&&MP_LiftTraceUnsafe())return false;
#endif
 if(state.armed||state.fault||state.stop_pending_mask||wheel_stop_pending||MP_Fault()||
    parallel.fault||parallel.pending_stop)return false;
 if((parallel.armed||MP_Busy())&&(!linked||!speed||!MP_ChassisLinked(HAL_GetTick())))return false;
 if(speed){last_wheel_command=HAL_GetTick();wheel_command_seen=true;}
 return true;
}

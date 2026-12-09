/* Real APP + MR/PV + CAN2 adapter + DM FSM, backed only by in-memory HAL.
 * No serial port, debugger, motor or device is opened by this executable. */
#define TEST_DEPLOYED_CONFIG
#define main adapter_fixture_main
#include "test_mechanism_port.c"
#undef main
#include "mechanism_remote.h"
#include "mechanism_parallel.h"
static char app_reply[512];
void Uart1_Puts(const char *s){snprintf(app_reply,sizeof app_reply,"%s",s);}
bool CanBridge_SetWheelKi(uint8_t x){(void)x;return true;}
bool CanBridge_SetWheelPidPreset(uint8_t x){(void)x;return true;}
bool CanBridge_SaveWheelPidPreset5(void){return true;}
bool CanBridge_PriorityStopWheels(void){return true;}
#include "../Core/Src/mechanism_app.c"

static uint32_t bits(float value){uint32_t out;memcpy(&out,&value,4);return out;}
static CanFrame_t disabled_feedback(void){
 CanFrame_t f={.id=0,.dlc=8,.data={1,0x80,0,0x80,0x08,0,30,30}};
 return f;
}
static void answer_frames(unsigned first){
 for(unsigned i=first;i<sends;i++){
  CanFrame_t f=sent_frames[i];if(f.ext)continue;
  if(f.id==0x7ff){
   assert(f.dlc==4&&f.data[2]==0x33); /* A cancelled start must never write parameters. */
   uint32_t value=0;
   switch(f.data[3]){
    case 0x0a:value=1;break;case 0x14:value=bits(10);break;
    case 0x00:value=bits(15);break;case 0x3c:value=bits(24);break;
    case 0x15:value=bits(12.5f);break;case 0x16:value=bits(1);break;
    case 0x17:value=bits(10);break;case 0x03:value=bits(.1f);break;
    case 0x09:value=2000;break;default:assert(false);
   }
   f.id=0;f.dlc=8;for(unsigned k=0;k<4;k++)f.data[4+k]=(uint8_t)(value>>(8*k));enqueue(f);
  }else if(f.id==1||f.id==0x101||f.id==0x201||f.id==0x301){
   assert(f.dlc==8);
   assert(f.data[7]!=0xfc); /* Never enable after a normal cancellation. */
   bool disable=true;for(unsigned k=0;k<7;k++)disable&=f.data[k]==0xff;
   assert(disable&&f.data[7]==0xfd); /* No movement target after cancellation. */
   enqueue(disabled_feedback());
  }
 }
}
static void setup_start(DM_State phase,unsigned step,bool use_parallel){
 if(can2_ready)finish_all_tx();
 rx_head=rx_tail=0;port_fault=can2_fault=false;
 step_moving=step_stopping=step_enabling=servo_started=servo_stopping=0;
 Mechanism_Init();wheel_seen=15;for(unsigned i=0;i<4;i++){wheel_at[i]=now;wheel_rpm[i]=0;}
 wheel_stop_pending=fault_handled=false;parallel_monitor=use_parallel;
 yaw.state=phase;yaw.step=(uint8_t)step;yaw.manual=true;yaw.manual_ms=now;
 yaw.mode=phase>=DM_WAIT_DISABLED?1:0;
 yaw.mode_uncertain=yaw.mode==0;
 yaw.state_at=yaw.last_poll=now;yaw.last_tx=now-10u;
 yaw.limits=(DM_Limits){12.5f,1,10};yaw.have_feedback=true;
 yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;
 if(use_parallel){parallel.armed=true;parallel.active=1;parallel.phase[0]=1;parallel.direction[0]=1;parallel.target[0]=250;}
 else {state.cfg.ready_mask=1;assert(MR_Arm(&state,now));state.active_axis=MR_YAW;state.effort=250;}
}
#ifndef STOP_INTEGRATION_ENTRY
#define STOP_INTEGRATION_ENTRY main
#endif
int STOP_INTEGRATION_ENTRY(void){
 static const DM_State phases[]={DM_PRECHECK,DM_PRECHECK,DM_WAIT_DISABLED,DM_WAIT_PRIMED,DM_WAIT_ENABLED};
 static const unsigned steps[]={0,8,8,14,14};
 for(unsigned mode=0;mode<2;mode++)for(unsigned c=0;c<sizeof phases/sizeof phases[0];c++){
  setup_start(phases[c],steps[c],mode!=0);
  unsigned first=sends;Mechanism_Stop();
  assert(!state.fault&&!parallel.fault&&!MP_Fault()&&yaw.manual_cancel);
  answer_frames(first);
  for(unsigned tick=0;tick<100&&yaw.state!=DM_DONE;tick++){
   finish_all_tx();now+=10;for(unsigned i=0;i<4;i++)wheel_at[i]=now;
   first=sends;Mechanism_Service();answer_frames(first);
   assert(!state.fault&&!parallel.fault&&!MP_Fault());
  }
  assert(yaw.state==DM_DONE&&!DM_Active(&yaw)&&!state.armed&&!parallel.armed);
 }
 /* A late renewal alone cannot restart a completed leg. Explicit US or
  * consumption of a proved PV stop supplies the new-intent zero boundary. */
 setup_start(DM_WAIT_ENABLED,14,false);yaw.state=DM_DONE;yaw.intent_latched=true;
 assert(MP_Output(0,MR_YAW,1000)&&yaw.state==DM_DONE);
 MP_StopAll();assert(MP_Output(0,MR_YAW,1000)&&yaw.state==DM_PRECHECK);
 setup_start(DM_WAIT_ENABLED,14,true);yaw.state=DM_DONE;yaw.intent_latched=true;
 yaw.have_feedback=true;yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;
 parallel.phase[0]=2;parallel.target[0]=-1000;parallel.last_command=parallel.last_poll=now;
 parallel.last_dispatch=now-13;parallel.cursor=0;bool restarted=false;
 for(unsigned t=1;t<=100;t++){
  finish_all_tx();parallel.last_command=now+t;
  PV_Poll(&parallel,now+t,7,MP_StoppedMask(now+t));
  if(yaw.state==DM_PRECHECK){restarted=true;break;}
 }
 assert(restarted&&!parallel.fault&&!MP_Fault());
 /* Explicit emergency command immediately disables, bypassing native braking. */
 setup_start(DM_WAIT_ENABLED,14,false);yaw.state=DM_RUNNING;yaw.command_velocity=.1f;
 unsigned emergency_first=sends;assert(Mechanism_Command("UX",2));
 assert(MP_Fault()&&yaw.fault==DM_EMERGENCY);
 bool immediate_fd=false;
 for(unsigned i=emergency_first;i<sends;i++)if(!sent_frames[i].ext&&sent_frames[i].data[7]==0xfd)immediate_fd=true;
 assert(immediate_fd);
 /* Staging a bounded trial is read-like: no frame or enable, and the port
  * rejects it if another axis/chassis is moving or yaw proof is stale. */
 setup_start(DM_WAIT_ENABLED,14,false);state.armed=false;state.active_axis=255;
 yaw.state=DM_DONE;yaw.armed=false;yaw.mode=2;yaw.mode_verified=true;yaw.mode_uncertain=false;yaw.prepared=true;
 yaw.manual_cancel=false;yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;
 diag_speed_valid=3;diag_speed_rpm10[0]=diag_speed_rpm10[1]=0;
 diag_speed_at[0]=diag_speed_at[1]=now;stationary_samples[0]=stationary_samples[1]=2;
 unsigned staged_first=sends;assert(MP_SetYawTrial(250,now)&&yaw.trial_pending_ms==250&&sends==staged_first);
 assert(!MP_SetYawTrial(251,now)&&yaw.trial_pending_ms==250&&sends==staged_first);
 step_moving=1;assert(!MP_SetYawTrial(500,now));step_moving=0;
 wheel_rpm[0]=1;assert(!MP_SetYawTrial(500,now));wheel_rpm[0]=0;
 yaw.last_rx=now-100;assert(!MP_SetYawTrial(500,now));yaw.last_rx=now;
 assert(MP_SetYawTrial(500,now)&&yaw.trial_pending_ms==500&&sends==staged_first);
 /* Trial-specific arm consumes the staged window through the real path.
  * If controller RAM is lost after arm, renewal cannot start an ordinary jog. */
 yaw_probe_seen=true;yaw_probe_at=now;finish_all_tx();
 assert(Mechanism_Command("UAW",3)&&state.armed&&trial_session_run==500);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010+00FA",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&yaw.state==DM_PRECHECK&&yaw.trial_run_ms==500&&yaw.trial_pending_ms==0);
  finish_all_tx();snprintf(h,sizeof h,"UH%08lX00020+00FA",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&state.armed&&yaw.state==DM_PRECHECK);
  DM_Config old=yaw.config;DM_Init(&yaw,old,yaw_send,0);finish_all_tx();
  snprintf(h,sizeof h,"UH%08lX00030+00FA",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&!state.armed&&yaw.state==DM_IDLE&&!MP_Fault());
 }
 /* True emergency and actual feedback speed protection still latch faults. */
 setup_start(DM_PRECHECK,0,false);DM_Emergency(&yaw,DM_EMERGENCY,now);Mechanism_Service();
 assert(MP_Fault()&&state.fault&&yaw.fault==DM_EMERGENCY);
 setup_start(DM_WAIT_ENABLED,14,false);yaw.state=DM_RUNNING;yaw.manual_velocity=.025f;
 CanFrame_t fast=disabled_feedback();fast.data[0]=0x11;
 unsigned velocity=(unsigned)((.2f+1)*4095/2+.5f);
 fast.data[3]=(uint8_t)(velocity>>4);fast.data[4]=(uint8_t)((velocity<<4)|8u);
 DM_Frame dm={.id=0,.len=8};memcpy(dm.data,fast.data,8);DM_OnFrame(&yaw,&dm,now);
 assert(yaw.state==DM_FAULT&&yaw.fault==DM_TOO_FAST);Mechanism_Service();assert(state.fault);
 puts("PASS real APP/MR/PV/port/DM: normal startup cancellation, no late enable, true emergency and speed faults retained");
 return 0;
}

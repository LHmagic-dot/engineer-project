/* Experimental port100 + real APP/MR/PV/DM, backed only by in-memory HAL.
 * No serial port, debugger, motor or device is opened by this executable. */
#define TEST_DEPLOYED_CONFIG
#define RC_YAW_BREAKAWAY_CAP_MNM 100
#define main adapter_fixture_main
#include "test_mechanism_port.c"
#undef main
#include "mechanism_remote.h"
#include "mechanism_parallel.h"
static char app_reply[1024];
void Uart1_Puts(const char *s){snprintf(app_reply,sizeof app_reply,"%s",s);}
bool CanBridge_SetWheelKi(uint8_t x){(void)x;return true;}
bool CanBridge_SetWheelPidPreset(uint8_t x){(void)x;return true;}
bool CanBridge_SaveWheelPidPreset5(void){return true;}
bool CanBridge_PriorityStopWheels(void){return true;}
#include "../Core/Src/mechanism_app.c"

static void test_setter_flags(void){
 DM_Controller saved=yaw;
 assert(!DM_EnableBreakawayProbe(NULL,.1f));
 assert(!DM_EnableBreakawayProbe(&yaw,.009f));
 assert(!DM_EnableBreakawayProbe(&yaw,.301f));
 assert(!DM_EnableBreakawayProbe(&yaw,NAN));
 assert(yaw.breakaway_cap_nm==saved.breakaway_cap_nm&&yaw.breakaway_enabled);
 assert(DM_Arm(&yaw));assert(!DM_EnableBreakawayProbe(&yaw,.2f));
 yaw.armed=false;
 for(DM_State s=DM_PRECHECK;s<=DM_FAULT;s++){
  if(s==DM_DONE)continue;
  yaw.state=s;assert(!DM_EnableBreakawayProbe(&yaw,.2f));
 }
 yaw=saved;
 assert(DM_EnableBreakawayProbe(&yaw,.2f));
 assert(DM_EnableBreakawayProbe(&yaw,.1f));
 assert(!memcmp(&yaw.config,&saved.config,sizeof yaw.config));
 assert(yaw.state==DM_IDLE&&!yaw.armed&&!yaw.breakaway_wait_zero);
}

int main(void){
 Mechanism_Init();
 assert(RC_YAW_BREAKAWAY_CAP_MNM==100&&yaw.breakaway_enabled);
 assert(fabsf(yaw.breakaway_cap_nm-.1f)<1e-6f&&yaw.breakaway.status==YB_IDLE);
 assert(!yaw.armed&&!yaw.breakaway_wait_zero&&yaw.state==DM_IDLE);
 test_setter_flags();

 /* Simulate the fresh disabled reply completing an already terminated probe.
  * All following stop/renewal calls use the production adapter and app paths. */
 yaw_trace_begin();
 yaw.state=DM_WAIT_OFF;yaw.state_at=yaw.last_poll=now;
 yaw.manual=true;yaw.manual_ms=now;yaw.breakaway_wait_zero=true;
 yaw.limits=(DM_Limits){12.5f,1,10};
 yaw.breakaway.status=YB_DONE_TIMEOUT;yaw.breakaway.reason=YB_REASON_TIMEOUT;
 enqueue((CanFrame_t){.id=RC_YAW_MASTER_ID,.dlc=8,
  .data={1,0x80,0,0x80,8,0,30,30}});
 MP_Service(now);assert(yaw.state==DM_DONE&&!DM_Active(&yaw));
 MP_YawTraceInfo before,after;MP_YawTraceEntry entry;
 assert(MP_GetYawTraceInfo(&before)&&before.session==1&&before.count==1&&before.frozen);
 assert(MP_GetYawTraceEntry(0,&entry)&&entry.at==now&&entry.status==0);

 for(unsigned i=0;i<3;i++){
  assert(MP_Output(0,MR_YAW,1000)&&yaw.state==DM_DONE);
  assert(MP_GetYawTraceInfo(&after)&&!memcmp(&before,&after,sizeof before));
 }
 assert(yaw.breakaway_wait_zero&&yaw.breakaway.reason==YB_REASON_TIMEOUT);

 /* Actual US command: clear new-intent latch while preserving final evidence. */
 assert(Mechanism_Command("US",2));
 assert(yaw.state==DM_DONE&&!yaw.breakaway_wait_zero&&yaw.breakaway.status==YB_IDLE);
 assert(yaw.breakaway_result_reason==YB_REASON_TIMEOUT);
 assert(MP_GetYawTraceInfo(&after)&&!memcmp(&before,&after,sizeof before));
 MP_Diagnostics d;MP_GetDiagnostics(&d,now);
 assert(d.yaw_probe_enabled&&d.yaw_probe_cap_mnm==100);
 assert(d.yaw_probe_status==YB_DONE_TIMEOUT&&d.yaw_probe_reason==YB_REASON_TIMEOUT);

 assert(MP_Output(0,MR_YAW,-1000)&&yaw.state==DM_PRECHECK);
 assert(yaw.breakaway_enabled&&fabsf(yaw.breakaway_cap_nm-.1f)<1e-6f);
 assert(yaw.breakaway_wait_zero&&yaw.manual_velocity==-.0001f);
 assert(yaw.breakaway.status==YB_IDLE&&yaw.breakaway_result_reason==YB_REASON_NONE);
 assert(yaw_trace_info.session==before.session+1&&yaw_trace_info.count==0);
 assert(!MP_GetYawTraceInfo(&after)); /* Active queries remain rejected. */
 puts("PASS probe port100: init/setter gates, DONE renew preserves trace, US unlocks and retains result, fresh intent resets session");
 return 0;
}

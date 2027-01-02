/* In-memory HAL, including production parser, motor port and DM state machine. */
#define STOP_INTEGRATION_ENTRY stop_fixture_main
#include "test_mechanism_stop_integration.c"

static void ready(void){
 now=1000;
 Mechanism_Init();
 wheel_seen=15;for(unsigned i=0;i<4;i++)wheel_at[i]=now;
 step_seen=step_prepared=diag_speed_valid=diag_pos_valid=3;
 for(unsigned i=0;i<2;i++){
  step_health[i]=3;step_status[i]=1;step_at[i]=diag_pos_at[i]=diag_speed_at[i]=now;
 }
 yaw_probe_seen=extend_open_verified=extend_x_verified=true;
 yaw_probe_at=now;
 assert(MP_ReadyMask(now)==7);
}
static void speed(unsigned i,int value){
 unsigned rpm10=(unsigned)abs(value);
 speed_waiting[i]=speed_sent[i]=true;speed_request[i]=now;
 CanFrame_t f={.ext=1,.id=step_id[i]<<8,.dlc=5,.data={0x35,value<0,rpm10>>8,rpm10,0x6b}};
 step_receive(&f,now);
}
static bool capture(void *p,unsigned a,int16_t e){
 ((int16_t*)p)[a]=e;return true;
}
static void ramp(void){
 int16_t effort[3]={0},goal[3]={14000,1000,-1000};
 PV_State pv;PV_Init(&pv,capture,effort);assert(PV_Arm(&pv,0,7));
 for(unsigned t=0;t<1600;t++){
  if(t%40==0)assert(PV_Command(&pv,t/40+1,goal,t));
  PV_Poll(&pv,t,7,7);assert(!pv.fault);
  assert(effort[1]>=0&&effort[1]<=1000&&effort[2]>=-1000&&effort[2]<=0);
  if(t==60)assert(effort[1]<100&&effort[2]>-150);
 }
 assert(!memcmp(goal,effort,sizeof goal));
 PV_Poll(&pv,1610,7,7);
 for(unsigned t=1620;t<1720;t+=10)PV_Poll(&pv,t,7,7);
 assert(pv.fault&&pv.fault_reason==PV_COMMAND_TIMEOUT&&!pv.armed);
}
int main(void){
 ready();ramp();
 assert(Mechanism_Command("U?",2)&&strstr(app_reply,",ymax=15000,"));
 assert(Mechanism_Command("UBC",3)&&parallel.armed);
 const char *uv="UV000000010001+36B0+03E8-03E8";
 assert(Mechanism_Command(uv,29)&&parallel.target[0]==14000&&parallel.target[1]==1000&&parallel.target[2]==-1000);
 int16_t bad[3]={15001,0,0};
 assert(!PV_Command(&parallel,2,bad,now));bad[0]=0;bad[1]=-1001;
 assert(!PV_Command(&parallel,2,bad,now));
 assert(MP_Output(NULL,MR_LIFT,parallel.target[1]));
 assert(!memcmp(last_frame.data,(uint8_t[]){0xf6,0,0,200,9,96,0,107},8));
 assert(MP_Output(NULL,MR_EXTEND,parallel.target[2]));
 assert(!memcmp(last_frame.data,(uint8_t[]){0xf6,1,0,140,3,32,0,107},8));
 assert(MP_Output(NULL,MR_YAW,parallel.target[0]));
 assert(fabsf(yaw.manual_velocity-1.4f)<1e-5f);
 assert(DM_NATIVE_MAX_SPEED_SETTING/10>=DM_COMMAND_LIMIT_RAD_S);
 assert(DM_FEEDBACK_RANGE_RAD_S>DM_RAW_SPEED_LIMIT_RAD_S);
 DM_Frame frame;assert(DM_PackVelocity(1,1.5f,&frame)&&!DM_PackVelocity(1,1.51f,&frame));
 /* Recorded ID5 release: -27.9 to -16.5 RPM while target reaches -4. */
 step_command_rpm10[0]=-280;
 note_step_command(0,-160,now);step_command_rpm10[0]=-160;
 now+=70;note_step_command(0,-40,now);step_command_rpm10[0]=-40;
 assert(step_speed_limit(0,-165)==300&&step_speed_limit(0,165)==150);
 speed(0,-165);assert(!MP_Fault());
 now+=90;assert(step_speed_limit(0,-165)==150);
 note_step_command(0,13,now);assert(!decel_start[0]);
 step_command_rpm10[0]=13;speed(0,57);assert(!MP_Fault());
 speed(0,151);assert(MP_Fault()&&fault_reason==1&&fault_axis==1);
 port_fault=false;fault_reason=0;
 diag_pos_at[1]=diag_speed_at[1]=++now;diag_pos_mag[1]=200;
 int rpm=-800;assert(!step_reference(1,&rpm,now));
 assert(MP_Fault()&&fault_reason==2&&fault_axis==2);
 XT_State x={0};XT_Sample a={.speed_valid=true,.position_valid=true};
 int16_t out;assert(XT_Update(&x,&a,1,800,800,0,&out)==XT_OK);
 a.position_at=a.speed_at=30;
 assert(XT_Update(&x,&a,1,800,800,30,&out)==XT_OK);
 a.position_at=a.speed_at=40;
 assert(XT_Update(&x,&a,1,800,800,40,&out)==XT_TRACKING_ERROR);
 XT_Reset(&x);assert(XT_Update(&x,&a,1,15,800,40,&out)==XT_OK);
 a.position_mag=71;a.position_at=a.speed_at=41;
 assert(XT_Update(&x,&a,1,15,800,41,&out)==XT_TRACKING_ERROR);
 /* Fault from ID6: 10.476 degrees at fc=163 must exceed 8.445.
  * Recreate the same error with an equivalent 97 ms stationary interval. */
 XT_Reset(&x);a=(XT_Sample){.speed_valid=true,.position_valid=true};
 assert(XT_Update(&x,&a,1,180,800,0,&out)==XT_OK);
 a.speed_at=a.position_at=97;
 assert(XT_Update(&x,&a,1,163,800,97,&out)==XT_TRACKING_ERROR);
 assert(fabsf(x.error_deg-10.476f)<.0001f);
 puts("PASS competition arm: UV, ramps, watchdog, X frames, DM, ripple, overspeed, tracking");
}

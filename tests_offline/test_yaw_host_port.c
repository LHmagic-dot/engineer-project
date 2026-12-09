/* Host-speed cap200 port/trace integration; fake HAL only, never a device. */
#define TEST_DEPLOYED_CONFIG
#define RC_YAW_HOST_SPEED_CAP_MNM 200
#define main adapter_fixture_main
#include "test_mechanism_port.c"
#undef main

int main(void){
 MP_Init();assert(yaw.host_speed_enabled&&!yaw.breakaway_enabled);
 assert(fabsf(yaw.host_speed_cap_nm-.2f)<1e-6f&&yaw.host_speed.status==YV_IDLE);
 assert(sizeof(MP_YawTraceEntry)==56);
 assert(!DM_EnableBreakawayProbe(&yaw,.1f));
 yaw.state=DM_RUNNING;yaw.manual=true;yaw.manual_ms=now;yaw.host_speed_wait_zero=true;
 yaw.last_poll=yaw.target_at=now;yaw.target_position=.002f;
 yaw.limits=(DM_Limits){12.5f,1,10};yaw.have_feedback=true;
 yaw.feedback.status=1;yaw.last_rx=now;
 assert(YV_Start(&yaw.host_speed,now-40u,0,.2f));
 for(unsigned i=0;i<5;i++){
  uint32_t at=now-40u+10u*i;
  assert(YV_PushFeedback(&yaw.host_speed,at,.0001f*i,0));
  (void)YV_Update(&yaw.host_speed,at,i==4?.05f:0);
 }
 assert(yaw.host_speed.ready&&yaw.host_speed.window_count==5);
 yaw_trace_begin();
 yaw.command_velocity=yaw.manual_velocity=.05f;yaw.last_tx=now-10u;
 now+=10;enqueue((CanFrame_t){.id=RC_YAW_MASTER_ID,.dlc=8,.data={0x11,0x80,1,0x80,8,0,30,30}});
 MP_Service(now);assert(yaw.host_speed.ready&&yaw_trace_mit_valid);
 int32_t expected_est=yaw_micro(yaw.host_speed.est_velocity);
 int32_t expected_integral=yaw_micro(yaw.host_speed.integral_nm);
 int32_t expected_output=yaw_micro(yaw.host_speed.output_nm);
 float committed=yaw.host_speed.committed_nm;assert(fabsf(committed)<=.2f);
 finish_all_tx();now+=10;
 enqueue((CanFrame_t){.id=RC_YAW_MASTER_ID,.dlc=8,.data={0x11,0x80,1,0x80,8,0,30,30}});
 MP_Service(now);assert(yaw.state==DM_RUNNING&&yaw_trace_info.count==2);
 MP_YawTraceEntry recorded=yaw_trace[1];
 assert(recorded.host_est_velocity_urad_s==expected_est);
 assert(recorded.host_integral_unm==expected_integral&&recorded.host_output_unm==expected_output);
 assert(recorded.host_window_age_ms==10&&recorded.host_window_span_ms==40&&recorded.host_window_count==5);
 assert(recorded.host_limited_flags&YV_LIMIT_SLEW);
 assert(recorded.command_urad_s==50000&&recorded.mit_valid&&recorded.mit_at==now-10u);
 MP_Diagnostics d;MP_GetDiagnostics(&d,now);
 assert(d.yaw_host_enabled&&d.yaw_host_cap_mnm==200&&d.yaw_host_ready);
 assert(d.yaw_host_window_count==5&&d.yaw_host_window_span_ms==40&&d.yaw_host_window_age_ms==0);
 assert(d.yaw_host_integral_unm>=-300000&&d.yaw_host_integral_unm<=300000);

 /* Late DONE renewals preserve evidence; explicit zero permits a fresh start. */
 DM_Stop(&yaw,now);assert(!yaw.host_speed.ready&&yaw.host_speed.integral_nm==0);
 finish_all_tx();yaw.state=DM_WAIT_OFF;yaw.state_at=now;
 now++;enqueue((CanFrame_t){.id=RC_YAW_MASTER_ID,.dlc=8,.data={1,0x80,1,0x80,8,0,30,30}});
 MP_Service(now);assert(yaw.state==DM_DONE);
 MP_YawTraceInfo before,after;assert(MP_GetYawTraceInfo(&before));
 assert(MP_Output(0,MR_YAW,1000)&&yaw.state==DM_DONE);
 assert(MP_GetYawTraceInfo(&after)&&!memcmp(&before,&after,sizeof before));
 MP_StopAll();assert(!yaw.host_speed_wait_zero&&yaw.host_speed.status==YV_IDLE);
 assert(MP_Output(0,MR_YAW,1000)&&yaw.state==DM_PRECHECK);
 assert(yaw_trace_info.session==before.session+1&&yaw_trace_info.count==0);

 /* Diagnostic byte fields saturate; ordinary mode records contain zeros. */
 yaw.state=DM_RUNNING;yaw.limits=(DM_Limits){12.5f,1,10};yaw.host_speed.window_count=1;yaw.host_speed.at[0]=now-300u;
 yaw.host_speed.window_span_ms=999;DM_Frame f={.id=RC_YAW_MASTER_ID,.len=8,.data={0x11,0x80,1,0x80,8,0,30,30}};
 yaw_trace_feedback(&f,now);assert(yaw_trace[0].host_window_age_ms==255&&yaw_trace[0].host_window_span_ms==255);
 yaw.host_speed_enabled=false;yaw_trace_feedback(&f,now);
 assert(yaw_trace[1].host_est_velocity_urad_s==0&&yaw_trace[1].host_integral_unm==0&&yaw_trace[1].host_output_unm==0);
 assert(yaw_trace[1].host_window_count==0&&yaw_trace[1].host_window_age_ms==0&&yaw_trace[1].host_window_span_ms==0);
 puts("PASS host port200: opt-in, real RX diagnostics/56B trace, DONE renewal/zero/new intent, saturated bytes and ordinary zeros");
 return 0;
}

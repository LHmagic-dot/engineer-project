#define STOP_INTEGRATION_ENTRY old_point_integration
#include "test_mechanism_stop_integration.c"
#undef STOP_INTEGRATION_ENTRY
static void point_setup(void){
 setup_start(DM_WAIT_ENABLED,14,false);state.armed=false;state.active_axis=255;
 yaw.state=DM_DONE;yaw.mode=3;yaw.mode_verified=yaw.prepared=true;yaw.mode_uncertain=false;yaw.armed=false;
 yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;yaw_probe_seen=true;yaw_probe_at=now;
 diag_speed_valid=3;diag_speed_rpm10[0]=diag_speed_rpm10[1]=0;
 diag_speed_at[0]=diag_speed_at[1]=now;stationary_samples[0]=stationary_samples[1]=2;
}
int main(void){
 point_setup();unsigned initial=sends;
 assert(Mechanism_Command("UWP+00C8",8));
 assert(yaw.point_pending&&yaw.trial_pending_ms==844);
 for(unsigned i=initial;i<sends;i++)if(!sent_frames[i].ext)assert(sent_frames[i].dlc==8&&sent_frames[i].data[7]==0xfd);
 assert(MP_YawTrialPendingMs(now)==844&&MP_YawTrialIntentValid(844)&&!MP_YawTrialIntentValid(625));
 assert(Mechanism_Command("UWP+00FB",8)&&yaw.trial_pending_ms==844);
 finish_all_tx();assert(Mechanism_Command("UAWC",4)&&state.armed&&compact_acks&&trial_session_run==844);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010+1388",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&yaw.state==DM_PRECHECK&&yaw.point_active&&!yaw.point_pending&&yaw.trial_run_ms==844);
  assert(!strncmp(app_reply,"UK,H,",5));
 }
 MP_Diagnostics d;MP_GetDiagnostics(&d,now);assert(d.yaw_point&&d.yaw_positioning&&d.yaw_point_delta_urad==200000);
 point_setup();assert(Mechanism_Command("UWP-00C8",8)&&yaw.point_plan.delta<0);finish_all_tx();
 assert(Mechanism_Command("UAW",3)&&state.armed);yaw.trial_pending_ms=0;yaw.point_pending=false;
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010-1388",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&yaw.state==DM_DONE&&yaw.trial_run_ms==0);
 }
 puts("PASS point real protocol: fixed signed goal,computed duration,leased purpose, lost intent cannot start");return 0;
}

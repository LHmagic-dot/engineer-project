#define STOP_INTEGRATION_ENTRY low_old_integration
#include "test_mechanism_stop_integration.c"
#undef STOP_INTEGRATION_ENTRY
int main(void){
 setup_start(DM_WAIT_ENABLED,14,false);state.armed=false;state.active_axis=255;
 yaw.state=DM_DONE;yaw.mode=3;yaw.mode_verified=yaw.prepared=true;yaw.mode_uncertain=false;yaw.armed=false;
 yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;yaw_probe_seen=true;yaw_probe_at=now;
 diag_speed_valid=3;diag_speed_rpm10[0]=diag_speed_rpm10[1]=0;
 diag_speed_at[0]=diag_speed_at[1]=now;stationary_samples[0]=stationary_samples[1]=2;
 MP_Diagnostics d;MP_GetDiagnostics(&d,now);
 assert(d.yaw_command_limit==.5f&&d.yaw_raw_speed_limit==.65f&&d.yaw_trial_travel_limit==.315f);
 assert(MP_YawRequiredTrialRun()==625&&!MP_SetYawTrial(250,now)&&!MP_SetYawTrial(500,now));
 assert(MP_SetYawTrial(625,now)&&MP_YawTrialPendingMs(now)==625&&MP_YawTrialIntentValid(625));
 finish_all_tx();assert(Mechanism_Command("UA",2)&&!state.armed);
 assert(Mechanism_Command("UB",2)&&!parallel.armed);
 assert(Mechanism_Command("UAW",3)&&state.armed&&trial_session_run==625);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010+1388",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&yaw.state==DM_PRECHECK&&yaw.trial_run_ms==625&&yaw.config.velocity==.5f);
  finish_all_tx();snprintf(h,sizeof h,"UH%08lX00020+0BB8",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&yaw.state==DM_FAULT&&!state.armed);
 }
 for(unsigned i=0;i<sends;i++)if(!sent_frames[i].ext&&sent_frames[i].dlc==8)assert(sent_frames[i].data[7]!=0xfc);
 puts("PASS high real adapter: capability,625 staging, ordinary arm denied,5000 leased intent, changed target safely rejected");return 0;
}

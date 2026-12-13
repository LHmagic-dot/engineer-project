#define STOP_INTEGRATION_ENTRY remote_old_integration
#include "test_mechanism_stop_integration.c"
#undef STOP_INTEGRATION_ENTRY
static void remote_setup(void){
 setup_start(DM_WAIT_ENABLED,14,false);state.armed=false;state.active_axis=255;
 yaw.state=DM_DONE;yaw.mode=3;yaw.mode_verified=yaw.prepared=true;yaw.mode_uncertain=false;yaw.armed=false;
 yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;yaw_probe_seen=true;yaw_probe_at=now;
 diag_speed_valid=3;diag_speed_rpm10[0]=diag_speed_rpm10[1]=0;diag_speed_at[0]=diag_speed_at[1]=now;
 stationary_samples[0]=stationary_samples[1]=2;
 step_prepared=step_seen=3;diag_pos_valid=3;extend_open_verified=extend_x_verified=true;
 for(unsigned i=0;i<2;i++){step_at[i]=diag_pos_at[i]=now;step_health[i]=3;step_status[i]=1;}
}
static void linked_remote(void){
 remote_setup();
 CanFrame_t f={.ext=1,.id=0x100,.dlc=7,.data={0xf6,0,0,20,10,0,0x6b}};
 assert(Mechanism_Command("U?",2)&&strstr(app_reply,"mix=1"));
 assert(Mechanism_AllowRaw(&f));wheel_rpm[0]=20;
 assert(Mechanism_Command("UBC",3)&&!parallel.armed);
 assert(Mechanism_Command("UBD",3)&&!parallel.armed); /* no accepted CAN submission */
 recent_wheels=2;
 assert(Mechanism_Command("UBD",3)&&parallel.armed&&strstr(app_reply,"vd=1"));
 char v[40];snprintf(v,sizeof v,"UV%08lX0001+0DAC+0096-0096",(unsigned long)token);
 assert(Mechanism_Command(v,29)&&parallel.armed);
 for(unsigned i=0;i<4;i++){finish_all_tx();now+=13;Mechanism_Service();}
 assert(parallel.active==7);assert(MP_Busy());assert(Mechanism_AllowRaw(&f));
 CanFrame_t en={.ext=1,.id=0x100,.dlc=5,.data={0xf3,0xab,1,0,0x6b}};
 assert(!Mechanism_AllowRaw(&en));
 assert(Mechanism_Command("US",2)&&!parallel.armed);
 assert(Mechanism_AllowRaw(&f)); /* smooth stop cannot block chassis renewals */
 finish_all_tx();now+=10;Mechanism_Service();assert(!state.fault);
 remote_setup();wheel_rpm[0]=20;
 assert(Mechanism_Command("UBD",3)&&parallel.armed);
 recent_wheels=0;braking_wheels=2;
 assert(MP_ChassisLinked(now)&&!MP_ChassisStill(now));
 wheel_at[2]=now-300;Mechanism_Service();
 assert(Mechanism_Command("UF?",3)&&strstr(app_reply,"why=STALE,wheel=3,rpm=0,age=300"));
 braking_wheels=0;
 assert(state.fault&&!parallel.armed&&!Mechanism_AllowRaw(&f));
 remote_setup();assert(Mechanism_Command("UBD",3)&&parallel.armed);
 wheel_timeout=2;Mechanism_Service();assert(state.fault&&!parallel.armed);
 wheel_timeout=recent_wheels=0;
 remote_setup();assert(Mechanism_Command("UBD",3)&&parallel.armed);
 wheel_rpm[1]=12;Mechanism_Service();assert(state.fault&&!parallel.armed);
 wheel_rpm[1]=0;now+=10;
 assert(Mechanism_Command("UF?",3)&&strstr(app_reply,"why=MOTION,wheel=2,rpm=12,age=0"));
 remote_setup();assert(Mechanism_Command("UWH+00C8",8)&&yaw.point_pending);
 yaw.last_rx=now-301;
 assert(Mechanism_Command("UBD",3)&&!parallel.armed);
 wheel_command_seen=false;
 puts("PASS linked remote: moving start, parallel renewals, stop tail, stale wheel, expiry and unexpected motion");
}
int main(void){
 linked_remote();
 remote_setup();assert(Mechanism_Command("UBH",3)&&parallel.armed&&strstr(app_reply,"jh=1"));
 {char v[40];snprintf(v,sizeof v,"UV%08lX0001+0DAC+0000+0000",(unsigned long)token);
  assert(Mechanism_Command(v,29)&&parallel.armed);
  yaw.state=DM_RUNNING;yaw.manual=true;yaw.manual_ms=now;yaw.native_decel=-.01875f;yaw.gear_ratio=10;
  yaw.limits=(DM_Limits){12.5f,1,10};yaw.command_velocity=.35f;yaw.target_position=1;
  assert(MP_Output(0,0,0)&&yaw.jog_hold&&yaw.state==DM_STOPPING);
  yaw.state=DM_HOLDING;yaw.point_arrived=true;yaw.have_feedback=true;yaw.feedback.status=1;yaw.last_rx=yaw.last_tx=yaw.servo_at=now;
  assert(MP_StoppedMask(now)&1);assert(MP_Busy());
  assert(Mechanism_Command("U?",2)&&strstr(app_reply,"jh=2"));
  now+=5;snprintf(v,sizeof v,"UV%08lX0002+0000+0096+0000",(unsigned long)token);
  assert(Mechanism_Command(v,29)&&yaw.manual_ms==now);
  assert(Mechanism_Command("US",2)&&yaw.state==DM_WAIT_OFF&&!yaw.jog_hold);}

 remote_setup();assert(Mechanism_Command("UBC",3)&&parallel.armed&&compact_acks);
 {char v[40];snprintf(v,sizeof v,"UV%08lX0001+1388+0000+0000",(unsigned long)token);
  assert(Mechanism_Command(v,(unsigned)strlen(v))&&parallel.target[0]==5000&&!strncmp(app_reply,"UK,V,",5));}
 for(unsigned step=0;step<4&&yaw.state==DM_DONE;step++){
  finish_all_tx();now+=20;for(unsigned i=0;i<4;i++)wheel_at[i]=now;Mechanism_Service();}
 assert(yaw.state==DM_PRECHECK&&yaw.config.velocity==.5f&&yaw.trial_run_ms==0);
 remote_setup();assert(Mechanism_Command("UAC",3)&&state.armed);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010+1388",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&yaw.state==DM_PRECHECK);}
 remote_setup();assert(Mechanism_Command("UWH+00C8",8)&&yaw.point_pending&&yaw.point_hold&&yaw.trial_pending_ms==844);
 finish_all_tx();assert(Mechanism_Command("UAWC",4)&&state.armed);
 {char h[32];snprintf(h,sizeof h,"UH%08lX00010+1388",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&yaw.state==DM_PRECHECK&&yaw.point_hold&&yaw.point_active);}
 finish_all_tx();yaw.state=DM_HOLDING;yaw.point_arrived=true;yaw.manual_ms=yaw.last_poll=yaw.last_rx=yaw.last_tx=yaw.servo_at=now;
 yaw.mode=3;yaw.mode_verified=yaw.prepared=yaw.have_feedback=yaw.have_position=true;yaw.mode_uncertain=false;
 yaw.limits=(DM_Limits){12.5f,1,10};yaw.settle_tolerance=4*12.5f/65535.0f;
 yaw.native_accel=.01875f;yaw.native_decel=-.01875f;yaw.native_max_speed=6;yaw.gear_ratio=10;
 yaw.target_position=yaw.final_target=yaw.feedback.position=0;yaw.feedback.status=1;yaw.feedback.velocity=0;
 now+=10;
 {char h[32];snprintf(h,sizeof h,"UH%08lX00020+1388",(unsigned long)token);
  assert(Mechanism_Command(h,(unsigned)strlen(h))&&yaw.state==DM_HOLDING&&yaw.point_arrived&&MP_Busy()&&!MP_Fault());}
 {unsigned frames=sends;uint32_t sequence=state.last_sequence;
  assert(Mechanism_Command("UP",2)&&!strncmp(app_reply,"UP,s=11",7)&&strstr(app_reply,"h=1,a=1"));
  assert(sends==frames&&state.last_sequence==sequence&&yaw.state==DM_HOLDING);}
 {finish_all_tx();step_prepared=0;parallel_monitor=false;diag_query_at=now-100;yaw.last_rx=now-100;unsigned frames=sends;
  unsigned old_query=diag_query_slot;uint32_t old_query_at=diag_query_at;
  assert(Mechanism_Command("UP",2)&&!strncmp(app_reply,"UP,s=11",7));
  assert(sends==frames&&diag_query_slot==old_query&&diag_query_at==old_query_at);
  MP_YawPointStatus point;MP_GetYawPointStatus(&point,now);assert(!point.valid&&!point.arrived&&yaw.point_arrived);
  yaw.last_poll=yaw.last_rx=yaw.manual_ms=now;}
 assert(Mechanism_Command("US",2));
 assert(yaw.state==DM_WAIT_OFF&&!yaw.point_arrived);
 puts("PASS normal remote: compact normal arm, yaw5000 vector capability, MCU owns shaping, unstaged continuous intent");return 0;
}

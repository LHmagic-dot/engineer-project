#define HIGH_NATIVE_TEST_ENTRY high_math_main
#include "test_yaw_native_high.c"
#undef HIGH_NATIVE_TEST_ENTRY
int main(void){
 DM_Controller m;Motor b;uint32_t t=high_running(&m,&b,.3f,100);
 CHECK(m.state==DM_RUNNING);
 if(RC_YAW_NATIVE_BW_TUNING)CHECK(m.native_filter_bw==(float)RC_YAW_NATIVE_BW_HZ&&b.bw==(float)RC_YAW_NATIVE_BW_HZ);
 if(m.state==DM_RUNNING){
  m.run_at=t-400;m.command_velocity=.3f;m.target_position=m.feedback.position+.05f;m.target_at=t;
  m.servo_velocity=.3f;m.servo_at=t-10;m.last_tx=t-10;m.last_poll=m.last_rx=t;b.clock=t;DM_Poll(&m,t);
  CHECK(fabsf(value(le(b.frame[b.tail-1].data))-.3f)<1e-6f);
  m.state=DM_SETTLING;m.stop_started=t;m.stop_budget_ms=1500;m.final_target=m.target_position;
  m.command_velocity=0;m.servo_velocity=0;m.stable=false;float goal=m.final_target;
  for(unsigned i=0;i<23;i++){
   t+=10;m.last_poll=m.last_rx=t;b.clock=t;m.last_tx=t-10;m.servo_at=t-10;
   DM_Frame f=feedback(&m,goal-.02f,0,0,1);DM_OnFrame(&m,&f,t);DM_Poll(&m,t);
   CHECK(m.final_target==goal);
   if(m.state==DM_SETTLING)CHECK(value(le(b.frame[b.tail-1].data))==0);
  }
  CHECK(m.state==DM_WAIT_OFF);
  for(unsigned i=0;i<10&&m.state!=DM_DONE;i++){t+=10;b.clock=t;pump(&m,&b,t);DM_Poll(&m,t);}
  CHECK(m.state==DM_DONE&&!b.enabled&&m.final_target==goal);
 }
 /* Nonmanual positioning still corrects the same residual; it cannot pass
  * its endpoint proof just because the manual velocity path was changed. */
 t=high_running(&m,&b,.3f,100);if(m.state==DM_RUNNING){
  m.manual=false;m.trial_run_ms=0;m.trial_window_active=false;m.state=DM_SETTLING;
  m.stop_started=t;m.stop_budget_ms=1500;m.final_target=m.feedback.position+.01f;
  m.target_position=m.final_target;m.command_velocity=0;m.servo_velocity=0;
  for(unsigned i=0;i<5;i++){t+=10;m.last_poll=m.last_rx=t;m.servo_at=t-10;m.last_tx=t-10;b.clock=t;DM_Poll(&m,t);}
  CHECK(m.state==DM_SETTLING&&value(le(b.frame[b.tail-1].data))>0&&!m.stable);
  m.servo_velocity=0;m.stable=true;m.stable_at=t-200;m.last_poll=m.last_rx=t;
  DM_Frame not_at_goal=feedback(&m,m.final_target-.01f,0,0,1);DM_OnFrame(&m,&not_at_goal,t);
  CHECK(m.state==DM_SETTLING&&!m.stable);
 }
 printf("TELEOP %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

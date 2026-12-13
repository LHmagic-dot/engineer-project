#define HIGH_NATIVE_TEST_ENTRY high_remote_unused
#include "test_yaw_native_high.c"
#undef HIGH_NATIVE_TEST_ENTRY
static uint32_t remote_running(DM_Controller *m,Motor *b,float v){
 setup(m,b,3);uint32_t t=prepared(m,b,100);CHECK(DM_ManualJog(m,v,t));
 for(unsigned i=0;i<200&&m->state!=DM_RUNNING&&m->state!=DM_FAULT;i++,t+=10){b->clock=t;pump(m,b,t);CHECK(DM_ManualJog(m,v,t));DM_Poll(m,t);}
 CHECK(m->state==DM_RUNNING&&m->trial_run_ms==0&&m->trial_window_active==(RC_YAW_COMMISSIONING!=0));return t;
}
#ifndef REMOTE_TEST_ENTRY
#define REMOTE_TEST_ENTRY main
#endif
int REMOTE_TEST_ENTRY(void){
 DM_Controller m;Motor b;
#if !RC_YAW_COMMISSIONING
 for(unsigned scenario=0;scenario<5;scenario++){
  uint32_t t=remote_running(&m,&b,.35f);
  for(unsigned i=0;i<80;i++,t+=10){pump(&m,&b,t);CHECK(DM_ManualJog(&m,.35f,t));DM_Poll(&m,t);}
  unsigned enables=b.enables,disables=b.disables;b.relax=-.079f;b.clock=t;
  CHECK(DM_ReleaseJog(&m,t)&&m.jog_hold&&m.state==DM_STOPPING);
  for(unsigned i=0;i<140&&m.state!=DM_HOLDING&&m.state!=DM_FAULT;i++,t+=10){
   pump(&m,&b,t);DM_RenewJogHold(&m,t);DM_Poll(&m,t);
  }
  CHECK(m.state==DM_HOLDING&&m.point_arrived&&m.final_target==m.feedback.position);
  float goal=m.final_target;
  for(unsigned i=0;i<220;i++,t+=10){
   pump(&m,&b,t);DM_RenewJogHold(&m,t);DM_Poll(&m,t);
   CHECK(m.final_target==goal&&m.state==DM_HOLDING&&b.enabled&&b.disables==disables);
  }
  b.clock=t;
  if(scenario==0){
   CHECK(DM_ManualJog(&m,-.35f,t)&&m.state==DM_RUNNING&&!m.jog_hold);
   CHECK(m.command_velocity==0&&m.remote_filter.x3==0&&b.enables==enables);
   for(unsigned i=0;i<60;i++,t+=10){pump(&m,&b,t);CHECK(DM_ManualJog(&m,-.35f,t));DM_Poll(&m,t);}
   CHECK(m.command_velocity<-.3f&&m.state==DM_RUNNING);
  }else if(scenario==1){
   m.manual_ms=t-150;DM_RenewJogHold(&m,t);DM_Poll(&m,t);
   CHECK(m.state==DM_WAIT_OFF&&!m.jog_hold);
   b.clock=t+200;m.last_poll=t+200;m.last_rx=t+180;m.feedback.status=0;m.feedback.velocity=-.316f;
   DM_Poll(&m,t+200);CHECK(m.fault==DM_OFF_MOVING);
  }else if(scenario==2){
   DM_Frame fb=feedback(&m,goal+.005f,0,0,1);DM_OnFrame(&m,&fb,t);DM_Poll(&m,t);
   CHECK(m.final_target==goal&&m.servo_velocity<0&&m.servo_velocity>=-.05f);
   DM_Stop(&m,t);CHECK(m.state==DM_WAIT_OFF&&!m.jog_hold);
  }else if(scenario==3){
   m.last_rx=t-100;DM_Poll(&m,t);CHECK(m.fault==DM_NO_FEEDBACK);
  }else{
   DM_Frame fb=feedback(&m,goal,.7f,0,1);DM_OnFrame(&m,&fb,t);CHECK(m.fault==DM_TOO_FAST);
  }
 }
#endif
 for(unsigned sign=0;sign<2;sign++){
  float v=sign?-.5f:.5f;uint32_t t=remote_running(&m,&b,v),start=m.run_at;
  while(m.state==DM_RUNNING&&(uint32_t)(t-start)<3000){
   b.clock=t;pump(&m,&b,t);CHECK(DM_ManualJog(&m,v,t));DM_Poll(&m,t);t+=10;
  }
  CHECK(m.state==DM_RUNNING&&fabsf(m.command_velocity-v)<1e-5f);
  b.clock=t;CHECK(DM_ManualJog(&m,0,t)&&m.state==DM_STOPPING&&m.stop_duration_ms==500);
  float goal=m.final_target;
  for(unsigned i=0;i<150&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){b.clock=t;pump(&m,&b,t);DM_Poll(&m,t);CHECK(m.final_target==goal);}
  CHECK(m.state==DM_DONE&&!b.enabled&&m.fault==DM_OK);
 }
 uint32_t t=remote_running(&m,&b,.5f);
 m.manual_ms=t;
 for(unsigned i=1;i<=15;i++){uint32_t at=t+i*10;b.clock=at;pump(&m,&b,at);DM_Poll(&m,at);}
 CHECK(m.state==DM_STOPPING&&m.fault==DM_OK);
 printf("REMOTE %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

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

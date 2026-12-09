/* .5rad/s profile: real FSM, analytic reference, bounded one-shot trial. */
#define main low_common_main
#include "test_dm_j4310_yaw_guard.c"
#undef main
static uint32_t high_running(DM_Controller *m,Motor *b,float demand,uint32_t origin){
 setup(m,b,3);uint32_t t=prepared(m,b,origin);
 CHECK(fabsf(m->native_accel-.01875f)<1e-7f&&fabsf(m->native_decel+.01875f)<1e-7f&&fabsf(m->native_max_speed-6)<1e-6f);
 CHECK(DM_SetManualTrial(m,625,t));
 if(!DM_ManualJog(m,demand,t)){CHECK(false);return t;}
 for(unsigned i=0;i<200&&m->state!=DM_RUNNING&&m->state!=DM_FAULT;i++,t+=10){b->clock=t;pump(m,b,t);CHECK(DM_ManualJog(m,demand,t));DM_Poll(m,t);}
 CHECK(m->state==DM_RUNNING&&m->trial_run_ms==625);return t;
}
#ifndef HIGH_NATIVE_TEST_ENTRY
#define HIGH_NATIVE_TEST_ENTRY main
#endif
int HIGH_NATIVE_TEST_ENTRY(void){
 CHECK(DM_COMMAND_LIMIT_RAD_S==.5f&&DM_RAW_SPEED_LIMIT_RAD_S==.65f&&DM_TRIAL_TRAVEL_RAD==.315f);
 DM_Frame f;CHECK(DM_PackVelocity(1,.5f,&f)&&!DM_PackVelocity(1,.5001f,&f));
 for(unsigned sign=0;sign<2;sign++)for(unsigned level=0;level<3;level++){
  DM_Controller m;Motor b;float v=(sign?1:-1)*(level==0?.2f:level==1?.3f:.5f);
  uint32_t t=high_running(&m,&b,v,sign?UINT32_MAX-1500u:100u);
  if(m.state!=DM_RUNNING)continue;
  uint32_t start=m.run_at;float p0=m.trial_origin,lastv=m.command_velocity;
  float T=ceilf(1875*fabsf(v)/1.875f)*.001f;
  while(m.state==DM_RUNNING&&(uint32_t)(t-start)<800u){
   b.clock=t;pump(&m,&b,t);CHECK(DM_ManualJog(&m,v,t));DM_Poll(&m,t);
   if(m.state==DM_RUNNING){
    float elapsed=(float)(uint32_t)(t-start)*.001f,u=fminf(1,elapsed/T),u2=u*u,u4=u2*u2;
    float expected=v*(T*(2.5f*u4-3*u4*u+u4*u2)+fmaxf(0,elapsed-T));
    CHECK(fabsf(m.target_position-p0-expected)<2e-6f);
    CHECK(fabsf(m.command_velocity-v*DM_Smooth(u))<2e-6f);
    CHECK(fabsf(m.command_velocity-lastv)<=.018751f);lastv=m.command_velocity;
   }
   t+=10;
  }
  CHECK(m.state==DM_STOPPING&&m.trial_dwell_complete&&m.stop_started-start>=625u&&m.stop_started-start<=655u);
  float goal=m.final_target;CHECK(fabsf(goal-p0-v*.625f)<2e-6f);
  CHECK(m.stop_duration_ms==(uint32_t)ceilf(1875*fabsf(v)/1.875f));
  for(unsigned i=0;i<200&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){b.clock=t;pump(&m,&b,t);DM_Poll(&m,t);CHECK(m.final_target==goal);}
  CHECK(m.state==DM_DONE&&!b.enabled&&!m.trial_window_active&&fabsf(m.pre_disable_error)<=m.settle_tolerance);
 }
 DM_Controller m;Motor b;uint32_t t=high_running(&m,&b,.5f,100);
 if(m.state==DM_RUNNING){b.clock=t;CHECK(!DM_ManualJog(&m,.3f,t)&&m.state==DM_FAULT);}
 t=high_running(&m,&b,.5f,100);if(m.state==DM_RUNNING){b.clock=t;DM_Stop(&m,t);CHECK(m.state==DM_FAULT&&m.fault==DM_EMERGENCY);}
 t=high_running(&m,&b,.5f,100);if(m.state==DM_RUNNING){m.manual_ms=t-150u;b.clock=t;DM_Poll(&m,t);CHECK(m.state==DM_FAULT);}
 t=high_running(&m,&b,.5f,100);if(m.state==DM_RUNNING){m.last_poll=m.last_rx=t;b.clock=t;DM_Frame fb=feedback(&m,m.trial_origin+.316f,0,0,1);DM_OnFrame(&m,&fb,t);CHECK(m.state==DM_FAULT&&m.fault==DM_TOO_FAR);}
 /* Tick jitter cannot extend the fixed planned endpoint. */
 for(unsigned delay=1;delay<=29;delay+=28)for(unsigned wrap=0;wrap<2;wrap++){
  t=high_running(&m,&b,.5f,wrap?UINT32_MAX-1500u:100u);
  if(m.state!=DM_RUNNING)continue;
  uint32_t edge=m.run_at+DM_HIGH_TRIAL_RUN_MS;
  m.last_poll=m.last_rx=m.manual_ms=edge+delay;m.last_tx=m.servo_at=edge+delay-10;b.clock=edge+delay;
  DM_Poll(&m,edge+delay);
  CHECK(m.state==DM_STOPPING&&fabsf(m.final_target-m.trial_origin-.3125f)<2e-6f);
  CHECK(m.stop_started==edge+delay&&m.trial_dwell_complete);
 }
 setup(&m,&b,3);t=prepared(&m,&b,100);CHECK(!DM_Arm(&m));m.armed=true;CHECK(!DM_Start(&m,t));m.armed=false;
 CHECK(!DM_SetManualTrial(&m,250,t)&&!DM_SetManualTrial(&m,500,t)&&DM_SetManualTrial(&m,625,t));
 for(unsigned wrap=0;wrap<2;wrap++){
  t=high_running(&m,&b,.5f,wrap?UINT32_MAX-1500u:100u);
  if(m.state!=DM_RUNNING)continue;
  uint32_t edge=m.enabled_at+DM_TRIAL_ENABLE_MS;
  m.state=DM_SETTLING;m.stop_started=edge-1;m.stop_budget_ms=9999;m.last_poll=m.last_rx=m.manual_ms=edge-1;m.servo_at=edge-11;b.clock=edge-1;
  DM_Poll(&m,edge-1);CHECK(m.state==DM_SETTLING);
  m.last_poll=m.last_rx=edge;b.clock=edge;DM_Poll(&m,edge);CHECK(m.state==DM_FAULT&&m.fault==DM_STOP_TIMEOUT);
 }
 printf("HIGH SPEED %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

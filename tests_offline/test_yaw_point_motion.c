#define HIGH_NATIVE_TEST_ENTRY high_unused_main
#include "test_yaw_native_high.c"
#undef HIGH_NATIVE_TEST_ENTRY
static uint32_t point_running(DM_Controller *m,Motor *b,float d,uint32_t at){
 setup(m,b,3);uint32_t t=prepared(m,b,at);CHECK(DM_SetPointTrial(m,d,t));
 CHECK(m->point_pending&&m->trial_pending_ms==m->point_plan.duration_ms);
 CHECK(DM_ManualJog(m,d>0?.5f:-.5f,t));
 for(unsigned i=0;i<200&&m->state!=DM_RUNNING&&m->state!=DM_FAULT;i++,t+=10){b->clock=t;pump(m,b,t);CHECK(DM_ManualJog(m,d>0?.5f:-.5f,t));DM_Poll(m,t);}
 CHECK(m->state==DM_RUNNING&&m->point_active&&!m->point_pending&&DM_UsesPositionTarget(m));return t;
}
#ifndef POINT_TEST_ENTRY
#define POINT_TEST_ENTRY main
#endif
int POINT_TEST_ENTRY(void){
 DM_Controller m;Motor b;uint32_t t;
 memset(&m,0,sizeof m);m.command_history_count=2;m.command_history_head=2;
 m.command_history_at[0]=100;m.command_history_v[0]=.5f;m.command_history_at[1]=110;m.command_history_v[1]=0;
 CHECK(fabsf(DM_CommandAdvance(&m,120,18)-.004f)<1e-7f);
 m.command_history_at[0]=UINT32_MAX-9u;m.command_history_at[1]=0;
 CHECK(fabsf(DM_CommandAdvance(&m,10,18)-.004f)<1e-7f);
 m.command_history_v[0]=-.5f;CHECK(fabsf(DM_CommandAdvance(&m,10,18)+.004f)<1e-7f);
 CHECK(DM_CommandAdvance(&m,10,31)==0);m.command_history_count=0;CHECK(DM_CommandAdvance(&m,10,18)==0);
 t=point_running(&m,&b,.2f,100);
 if(m.state==DM_RUNNING){
  YP_Sample ref;CHECK(YP_Evaluate(&m.point_plan,400,&ref));m.run_at=t-400;
  m.feedback.position=m.trial_origin+ref.position-.009f;
  m.last_poll=m.last_rx=m.manual_ms=t;m.last_tx=m.servo_at=t-10;m.servo_velocity=ref.velocity;
  m.command_history_count=2;m.command_history_head=2;
  m.command_history_at[0]=t-20;m.command_history_at[1]=t-10;m.command_history_v[0]=m.command_history_v[1]=.5f;
  b.clock=t;DM_Poll(&m,t);float issued=value(le(b.frame[b.tail-1].data));
  if(RC_YAW_POINT_DELAY_MS==18)CHECK(fabsf(issued-ref.velocity)<3e-6f);
  else CHECK(issued>ref.velocity+.01f);
  m.state=DM_SETTLING;m.target_position=m.final_target;m.servo_velocity=0;m.stable=false;m.last_poll=m.last_rx=t;
  DM_Frame outside=feedback(&m,m.final_target-.005f,0,0,1);DM_OnFrame(&m,&outside,t);
  CHECK(m.state==DM_SETTLING&&!m.stable);
 }
 for(unsigned sign=0;sign<2;sign++){
  float d=sign?-.2f:.2f; t=point_running(&m,&b,d,sign?UINT32_MAX-1200u:100u);
  if(m.state!=DM_RUNNING)continue;
  float goal=m.trial_origin+d;uint32_t start=m.run_at;
  for(unsigned i=0;i<180&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){
   b.clock=t;pump(&m,&b,t);if(m.state<=DM_RUNNING)CHECK(DM_ManualJog(&m,sign?-.5f:.5f,t));DM_Poll(&m,t);
   CHECK(fabsf(m.final_target-goal)<1e-7f);
   if(m.state==DM_SETTLING||m.state==DM_WAIT_OFF||m.state==DM_DONE)CHECK(fabsf(m.final_target-goal)<1e-7f);
  }
  CHECK(m.state==DM_DONE&&!b.enabled&&m.trial_dwell_complete);
  CHECK(m.stop_started-start>=844&&m.stop_started-start<=874);
  CHECK(fabsf(m.post_disable_error)<=m.settle_tolerance);
 }
 t=point_running(&m,&b,.2f,100);if(m.state==DM_RUNNING){b.clock=t;DM_Stop(&m,t);CHECK(m.state==DM_FAULT);}
 setup(&m,&b,3);t=prepared(&m,&b,100);
 CHECK(!DM_SetPointTrial(&m,0,t));CHECK(!DM_SetPointTrial(&m,.251f,t));CHECK(!DM_SetPointTrial(&m,NAN,t));
 CHECK(DM_SetPointTrial(&m,.2f,t));unsigned frames=b.tail;CHECK(!DM_ManualJog(&m,-.5f,t));CHECK(b.tail==frames&&m.state==DM_DONE);
 CHECK(DM_Reset(&m)&&!m.point_pending&&!m.point_active&&m.trial_pending_ms==0);
 setup(&m,&b,3);t=prepared(&m,&b,100);CHECK(DM_SetPointTrial(&m,.2f,t));CHECK(DM_Prepare(&m,t));
 for(unsigned i=0;i<220&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10)tick(&m,&b,t,false);
 CHECK(m.state==DM_DONE&&m.point_pending&&m.trial_pending_ms==844&&m.point_plan.delta==.2f);
 CHECK(DM_ManualJog(&m,.5f,t));CHECK(DM_CancelManual(&m,t));
 for(unsigned i=0;i<150&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){b.clock=t;pump(&m,&b,t);DM_Poll(&m,t);}
 CHECK(b.enables==0&&!b.enabled);
 for(unsigned delay=1;delay<=29;delay+=28){
  t=point_running(&m,&b,.2f,100);uint32_t edge=m.run_at+844;
  m.last_poll=m.last_rx=m.manual_ms=edge+delay;m.last_tx=m.servo_at=edge+delay-10;b.clock=edge+delay;
  DM_Poll(&m,edge+delay);CHECK(m.state==DM_SETTLING&&m.trial_dwell_complete&&m.command_velocity==0);
  CHECK(m.final_target==m.trial_origin+m.point_plan.delta&&m.stop_started==edge+delay);
 }
 for(unsigned sign=0;sign<2;sign++){
  t=point_running(&m,&b,sign?-.25f:.25f,100);CHECK(m.state==DM_RUNNING&&m.point_plan.duration_ms==938);
  b.clock=t;CHECK(!DM_ManualJog(&m,sign?-.3f:.3f,t)&&m.state==DM_FAULT);
 }
 for(unsigned wrap=0;wrap<2;wrap++){
  t=point_running(&m,&b,.2f,wrap?UINT32_MAX-1200u:100u);
  uint32_t deadline=m.manual_ms+150;m.last_poll=m.last_rx=deadline;m.servo_at=deadline;b.clock=deadline;
  DM_Frame f=feedback(&m,m.feedback.position,0,0,1);DM_OnFrame(&m,&f,deadline);CHECK(m.state==DM_FAULT);
  t=point_running(&m,&b,.2f,wrap?UINT32_MAX-1200u:100u);deadline=m.enabled_at+1800;
  m.last_poll=m.last_rx=m.manual_ms=deadline;m.servo_at=deadline;b.clock=deadline;
  DM_Poll(&m,deadline);CHECK(m.state==DM_FAULT&&m.fault==DM_STOP_TIMEOUT);
 }
 printf("POINT MOTION %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

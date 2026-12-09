#define POINT_TEST_ENTRY point_motion_unused
#include "test_yaw_point_motion.c"
#undef POINT_TEST_ENTRY
static uint32_t holding(DM_Controller *m,Motor *b,float delta){
 setup(m,b,3);uint32_t t=prepared(m,b,100);CHECK(DM_SetPointHold(m,delta,t));
 CHECK(DM_ManualJog(m,delta>0?.5f:-.5f,t));
 for(unsigned i=0;i<400&&m->state!=DM_HOLDING&&m->state!=DM_FAULT;i++,t+=10){
  b->clock=t;pump(m,b,t);CHECK(DM_ManualJog(m,delta>0?.5f:-.5f,t));DM_Poll(m,t);
 }
 CHECK(m->state==DM_HOLDING&&m->point_arrived&&DM_Active(m)&&b->enabled);return t;
}
#ifndef POINT_HOLD_ENTRY
#define POINT_HOLD_ENTRY main
#endif
int POINT_HOLD_ENTRY(void){
 DM_Controller m;Motor b;
 setup(&m,&b,3);uint32_t initial=prepared(&m,&b,100);CHECK(DM_SetPointHold(&m,.2f,initial));
 unsigned before=b.tail;CHECK(DM_Arm(&m));CHECK(!DM_Start(&m,initial)&&!m.armed&&m.state==DM_DONE&&b.tail==before);
 for(unsigned sign=0;sign<2;sign++){
  float v=sign?-.5f:.5f;uint32_t t=holding(&m,&b,sign?-.2f:.2f);float goal=m.final_target;
  for(unsigned i=0;i<250&&m.state==DM_HOLDING;i++,t+=10){b.clock=t;pump(&m,&b,t);CHECK(DM_ManualJog(&m,v,t));DM_Poll(&m,t);CHECK(m.final_target==goal&&m.point_arrived&&b.enabled);}
  CHECK(m.state==DM_HOLDING&&m.point_arrived&&!m.trial_window_active);
  b.relax=.003f;b.clock=t;CHECK(DM_ManualJog(&m,0,t)&&m.state==DM_WAIT_OFF&&!m.point_arrived);
  for(unsigned i=0;i<30&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){b.clock=t;pump(&m,&b,t);DM_Poll(&m,t);}
  CHECK(m.state==DM_DONE&&!b.enabled&&fabsf(m.pre_disable_error)<=m.settle_tolerance);
  CHECK(fabsf(m.post_disable_error)>.0015f); /* Released relaxation is not held accuracy. */
 }
 uint32_t t=holding(&m,&b,.2f);m.manual_ms=t;uint32_t expired=t+150;
 m.last_poll=m.last_rx=expired;b.clock=expired;DM_Frame fb=feedback(&m,m.final_target,0,0,1);DM_OnFrame(&m,&fb,expired);
 CHECK(m.state==DM_WAIT_OFF&&!m.point_arrived);
 t=holding(&m,&b,.2f);float fixed=m.final_target;b.clock=t;
 fb=feedback(&m,fixed+.003f,0,0,1);DM_OnFrame(&m,&fb,t);CHECK(m.state==DM_HOLDING&&!m.point_arrived);
 m.last_tx=m.servo_at=t-10;m.last_poll=t;DM_Poll(&m,t);CHECK(value(le(b.frame[b.tail-1].data))<0&&m.final_target==fixed);
 setup(&m,&b,3);t=prepared(&m,&b,100);CHECK(DM_SetPointHold(&m,.2f,t)&&DM_ManualJog(&m,.5f,t));
 for(unsigned i=0;i<300&&m.state!=DM_SETTLING&&m.state!=DM_FAULT;i++,t+=10){b.clock=t;pump(&m,&b,t);CHECK(DM_ManualJog(&m,.5f,t));DM_Poll(&m,t);}
 CHECK(m.state==DM_SETTLING);b.clock=t;CHECK(DM_ManualJog(&m,0,t)&&m.state==DM_WAIT_OFF&&!m.point_arrived);
 unsigned enables=b.enables;
 for(unsigned i=0;i<40&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){b.clock=t;pump(&m,&b,t);DM_Poll(&m,t);}
 CHECK(m.state==DM_DONE&&b.enables==enables&&!b.enabled);
 t=holding(&m,&b,.2f);m.state=DM_SETTLING;m.point_arrived=false;
 expired=m.manual_ms+150;m.last_poll=m.last_rx=expired;b.clock=expired;
 fb=feedback(&m,m.final_target,0,0,1);DM_OnFrame(&m,&fb,expired);
 CHECK(m.state==DM_WAIT_OFF&&m.manual_cancel&&!m.point_arrived);
 printf("POINT HOLD %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

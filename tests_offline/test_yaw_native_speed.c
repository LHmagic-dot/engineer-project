/* Full real FSM regression plus signed native velocity and host-position loop. */
#define main native_common_main
#include "test_dm_j4310_yaw_guard.c"
#undef main
int main(void){
 int common=native_common_main();CHECK(common==0);
 DM_Frame packet;
 CHECK(DM_PackVelocity(1,-.1f,&packet)&&packet.id==0x201&&packet.len==4&&value(le(packet.data))==-.1f);
 CHECK(DM_PackVelocity(1,0,&packet)&&value(le(packet.data))==0);
 CHECK(!DM_PackVelocity(0,0,&packet)&&!DM_PackVelocity(16,0,&packet)&&!DM_PackVelocity(1,NAN,&packet)&&!DM_PackVelocity(1,.1001f,&packet));
 DM_Controller m;Motor b;setup(&m,&b,2);uint32_t t=running(&m,&b);
 CHECK(m.mode==3&&m.mode_verified&&b.mode==3);
 if(m.state==DM_RUNNING){
  float old=value(le(b.frame[b.tail-1].data));
  m.feedback.position=m.target_position-.01f;m.last_rx=m.last_poll=t;b.clock=t;
  DM_Poll(&m,t);float issued=value(le(b.frame[b.tail-1].data));
  CHECK(fabsf(issued-old)<=.00401f);
 }
 if(m.state==DM_RUNNING){
  m.state=DM_SETTLING;m.stop_started=t;m.stop_budget_ms=1500;m.final_target=1.01f;m.target_position=1.01f;
  float fixed=m.final_target,previous=m.servo_velocity;
  for(unsigned step=0;step<45;step++){
   t+=10;m.feedback.position=step<12?1:step<34?1.02f:fixed+.0001f;
   m.feedback.velocity=0;m.last_rx=m.last_poll=t;b.clock=t;DM_Poll(&m,t);
   DM_Frame last=b.frame[b.tail-1];float issued=value(le(last.data));
   CHECK(last.id==0x201&&last.len==4&&fabsf(issued-previous)<=.00401f&&m.final_target==fixed);
   previous=issued;
   if(step==11)CHECK(fabsf(issued-.04f)<1e-5f);
   if(step==33)CHECK(fabsf(issued+.04f)<1e-5f);
   if(step==44)CHECK(fabsf(issued)<1e-6f);
  }
 }
 /* The final velocity output allows exactly30ms cadence, rejects31ms,
  * and handles tick wrap identically. Error-band entry requests a smooth
  * stop; it cannot start the stable position proof while command is nonzero. */
 for(unsigned wrap=0;wrap<2;wrap++){
  setup(&m,&b,2);t=running(&m,&b);uint32_t now=wrap?5u:t+100u;
  m.state=DM_SETTLING;m.stop_started=now;m.stop_budget_ms=1500;m.final_target=m.target_position;
  m.servo_velocity=.02f;m.servo_at=now-30u;m.last_poll=now-30u;m.last_rx=now;m.last_tx=now-30u;
  m.feedback.position=m.final_target;m.feedback.velocity=0;b.clock=now;DM_Poll(&m,now);
  CHECK(m.state==DM_SETTLING&&m.fault==DM_OK&&m.servo_velocity>0);
  m.stable=true;m.stable_at=now-200u;m.last_poll=now;DM_Frame within=feedback(&m,m.final_target,0,0,1);
  DM_OnFrame(&m,&within,now);CHECK(m.state==DM_SETTLING&&!m.stable);
  now+=31;m.last_poll=now-10;m.last_rx=now;b.clock=now;DM_Poll(&m,now);
  CHECK(m.state==DM_FAULT&&m.fault==DM_LOOP_LATE);
 }
 /* Continue both signs through the complete FSM; final goals cannot drift
  * toward simulated feedback to make endpoint checks pass. */
 for(unsigned sign=0;sign<2;sign++)for(unsigned level=0;level<2;level++){
  setup(&m,&b,2);float demand=(sign?1:-1)*(level?.1f:.025f);
  CHECK(DM_ManualJog(&m,demand,100));t=100;
  for(unsigned i=0;i<200&&m.state!=DM_RUNNING&&m.state!=DM_FAULT;i++,t+=10){
   b.clock=t;pump(&m,&b,t);CHECK(DM_ManualJog(&m,demand,t));DM_Poll(&m,t);
  }
  CHECK(m.state==DM_RUNNING);uint32_t start=t;
  for(;t<start+400&&m.state==DM_RUNNING;t+=10){b.clock=t;pump(&m,&b,t);CHECK(DM_ManualJog(&m,demand,t));DM_Poll(&m,t);}
  b.clock=t;DM_Stop(&m,t);float goal=m.final_target;CHECK((goal-1.0003f)*demand>0);
  for(unsigned i=0;i<350&&m.state!=DM_DONE&&m.state!=DM_FAULT;i++,t+=10){b.clock=t;pump(&m,&b,t);DM_Poll(&m,t);CHECK(m.final_target==goal);}
  CHECK(m.state==DM_DONE&&fabsf(m.pre_disable_error)<=m.settle_tolerance&&!b.enabled);
 }
 printf("NATIVE SPEED %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

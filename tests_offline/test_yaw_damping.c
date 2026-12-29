/* Reproduce the pre-peak phase seen in EN1 UY frames, including the
 * native velocity wire packet, with no serial link and no physical motor. */
#define REMOTE_TEST_ENTRY existing_remote_suite
#include "test_yaw_remote.c"
#undef REMOTE_TEST_ENTRY

static uint32_t cruise(DM_Controller *m,Motor *b,float v){
 uint32_t t=remote_running(m,b,v);
 for(unsigned i=0;i<120;i++,t+=10){
  b->clock=t;pump(m,b,t);CHECK(DM_ManualJog(m,v,t));DM_Poll(m,t);
 }
 CHECK(m->state==DM_RUNNING&&fabsf(m->servo_velocity-v)<.00002f);
 return t;
}
static float sample(DM_Controller *m,Motor *b,uint32_t t,float goal,float v,float tau){
 b->clock=t;
 DM_Frame f=feedback(m,m->feedback.position,v,tau,1);
 DM_OnFrame(m,&f,t);CHECK(DM_ManualJog(m,goal,t));DM_Poll(m,t);
 CHECK(m->state==DM_RUNNING&&m->fault==DM_OK);
 CHECK(fabsf(m->command_velocity-m->servo_velocity)<1e-6f);
 return m->servo_velocity;
}
static void test_lag(float sign){
 DM_Controller m;Motor b;float goal=sign*.065f;
 uint32_t t=cruise(&m,&b,goal);
 CHECK(fabsf(sample(&m,&b,t,goal,sign*.027f,sign*.05f)-goal)<.00002f);t+=10;
 CHECK(fabsf(sample(&m,&b,t,goal,sign*.029f,-sign*.18f)-goal)<.00002f);t+=10;
 CHECK(fabsf(sample(&m,&b,t,goal,sign*.090f,sign*.18f)-goal)<.00002f);t+=10;
 /* mixf1, 40ms and 30ms before the high reading. */
 float first=sign*sample(&m,&b,t,goal,sign*.031f,sign*.154f);t+=10;
 float second=sign*sample(&m,&b,t,goal,sign*.045f,sign*.174f);t+=10;
 CHECK(first<.064f&&first>=.0599f);
 CHECK(second<first&&second>=.0549f);
 float before=m.servo_velocity;
 CHECK(DM_ReleaseJog(&m,t)&&m.jog_hold&&m.state==DM_STOPPING);
 CHECK(m.stop_velocity==before&&m.stop_duration_ms==100);
 for(unsigned k=0;k<=10;k++,t+=10){
  b.clock=t;DM_Frame f=feedback(&m,m.feedback.position,0,0,1);
  DM_OnFrame(&m,&f,t);DM_RenewJogHold(&m,t);DM_Poll(&m,t);
  CHECK(m.fault==DM_OK&&fabsf(m.servo_velocity)<=fabsf(before)+1e-6f);
  before=m.servo_velocity;
 }
 CHECK(m.state==DM_SETTLING&&fabsf(m.servo_velocity)<1e-6f);
}
static void test_budget(void){
 DM_Controller m;Motor b;float goal=-.065f;
 uint32_t t=cruise(&m,&b,goal);
 float last=.065f,loss=0;
 for(unsigned k=0;k<100;k++,t+=10){
  float cur=-sample(&m,&b,t,goal,-.026f,-.176f);
  CHECK(cur>=.05499f&&cur<=.06501f&&fabsf(cur-last)<=.00501f);
  if(k<50)loss+=(.065f-cur)*.01f;
  last=cur;
 }
 CHECK(loss>.0002f&&loss<.0012f);
 for(unsigned k=0;k<10;k++,t+=10)last=-sample(&m,&b,t,goal,-.065f,0.f);
 CHECK(fabsf(last-.065f)<.00002f);
 b.clock=t;DM_Frame f=feedback(&m,m.feedback.position,-.73f,0,1);DM_OnFrame(&m,&f,t);
 CHECK(m.fault==DM_TOO_FAST&&m.state==DM_FAULT);
 CHECK(m.feedback.velocity<-.65f);
}
/* 29 Dec, mixf1: a second rise in torque starts just 110 ms later.
 * An unconditional 250 ms refractory timer misses the larger peak. */
static void test_two_distinct_loads(void){
 DM_Controller m;Motor b;
 float g=-.065f;
 uint32_t t=cruise(&m,&b,g);
 static const float speed[]={.044f,.040f,.058f,.137f,.079f,.039f,.020f,.057f,.055f,.089f,.054f,.028f,.038f,.035f};
 static const float torque[]={.159f,.178f,.183f,.139f,.051f,.095f,.139f,.144f,.154f,.139f,.139f,.159f,.193f,.222f};
 float output[14];
 for(unsigned k=0;k<14;k++,t+=10)
  output[k]=-sample(&m,&b,t,g,-speed[k],-torque[k]);
 CHECK(output[0]<.064f&&output[1]<.060f);
 CHECK(output[11]<.064f&&output[12]<.060f&&output[13]<=.057f);
 float reduced=m.command_velocity;
 CHECK(DM_ReleaseJog(&m,t)&&m.stop_velocity==reduced);
 CHECK(fabsf(m.stop_velocity)<.060f);
}
static void test_stale_recovery(void){
 DM_Controller m;Motor b;float goal=.065f;
 uint32_t t=cruise(&m,&b,goal);
 CHECK(sample(&m,&b,t,goal,.03f,.16f)<goal-.003f);
 /* No use of stale torque as a new trigger. No carryover on a change of intent. */
 b.clock=t+10;m.last_rx=t-7;DM_Poll(&m,t+10);
 CHECK(m.fault==DM_OK&&!m.lag_active);
 CHECK(sample(&m,&b,t+20,goal,.03f,.16f)<goal-.003f);
 CHECK(m.lag_active);
 b.clock=t+30;CHECK(DM_ManualJog(&m,.040f,t+30));DM_Poll(&m,t+30);
 CHECK(!m.lag_active&&m.lag_trim==0);
 b.clock=t+40;DM_Frame f=feedback(&m,m.feedback.position,.03f,1.7f,1);
 DM_OnFrame(&m,&f,t+40);
 CHECK(m.fault==DM_OVER_TORQUE&&m.servo_velocity>=0);
}
static void test_timing(void){
 for(unsigned dir=0;dir<2;dir++){
  DM_Controller m;Motor b;float sign=dir?-1:1,goal=sign*.065f;
  uint32_t t=cruise(&m,&b,goal);
  float prior=.065f;
  const unsigned gaps[]={10,12,19,23,30,14,10,11,20,15,17};
  for(unsigned i=0;i<220;i++){
   float v=sign*sample(&m,&b,t,goal,sign*(i%9==0?.09f:.028f),sign*.176f);
   CHECK(v>.05498f&&v<=.06501f);
   CHECK(fabsf(v-prior)<.0101f);
   CHECK(m.lag_debt>=0&&m.lag_debt<=1.10f);
   prior=v;
   t+=gaps[i%(sizeof(gaps)/sizeof(gaps[0]))];
  }
  b.clock=t;m.manual_ms=t-150u;DM_Poll(&m,t);
  CHECK(m.state==DM_STOPPING&&m.fault==DM_OK);
  CHECK(fabsf(m.stop_velocity)<=.06501f);
 }
}
int main(void){
 test_stale_recovery();test_timing();
 test_two_distinct_loads();
 test_lag(1);test_lag(-1);test_budget();
 DM_Controller m;Motor b;
 uint32_t t=cruise(&m,&b,.35f);
 CHECK(fabsf(sample(&m,&b,t,.35f,.031f,.24f)-.35f)<.00002f);
 t=cruise(&m,&b,.065f);
 m.feedback.torque=.24f;m.feedback.velocity=.032f;m.last_rx=t-24;
 b.clock=t;DM_Poll(&m,t);CHECK(fabsf(m.servo_velocity-.065f)<.00002f);
 m.last_rx=t-90;DM_Poll(&m,t+10);CHECK(m.fault==DM_NO_FEEDBACK);
 printf("YAW_DAMPING %u checks, %u failures\n",checks,failures);
 return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

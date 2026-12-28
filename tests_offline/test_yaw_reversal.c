/* EN1 keyboard jog. Exercise the same arm, stop, stability, re-entry and
 * speed frames as a live speed_remote build, with an in-memory motor only. */
#define REMOTE_TEST_ENTRY old_remote_cases
#include "test_yaw_remote.c"
#undef REMOTE_TEST_ENTRY

static uint32_t arrive(DM_Controller *m,Motor *b,float v){
 uint32_t t=remote_running(m,b,v);
 for(unsigned i=0;i<75;i++,t+=10){
  pump(m,b,t);CHECK(DM_ManualJog(m,v,t));DM_Poll(m,t);
  if(i==18)CHECK(fabsf(m->command_velocity)<.55f*fabsf(v)); /* first launch unchanged */
 }
 CHECK(DM_ReleaseJog(m,t));
 uint32_t start=t;
 for(unsigned i=0;i<140&&m->state!=DM_HOLDING&&m->state!=DM_FAULT;i++,t+=10){
  pump(m,b,t);DM_RenewJogHold(m,t);DM_Poll(m,t);
 }
 CHECK(m->state==DM_HOLDING&&m->point_arrived&&m->jog_hold);
 CHECK(t-start>=DM_STABLE_MS+m->stop_duration_ms&&fabsf(m->servo_velocity)<1e-6f);
 return t;
}

static void ramp(float previous,float goal,unsigned wait,bool fast){
 DM_Controller m;Motor b;
 uint32_t t=arrive(&m,&b,previous);
 for(unsigned i=0;i<wait;i+=10,t+=10){
  pump(&m,&b,t);DM_RenewJogHold(&m,t);DM_Poll(&m,t);
 }
 float origin=m.feedback.position;
 unsigned enabled=b.enables;
 float last=0,slope=0,max_acc=0,max_jerk=0;
 uint32_t start=t;
 for(unsigned i=0;i<=26;i++,t+=10){
  pump(&m,&b,t);
  CHECK(DM_ManualJog(&m,goal,t));DM_Poll(&m,t);
  CHECK(m.state==DM_RUNNING&&m.fault==DM_OK&&b.enables==enabled);
  float v=m.servo_velocity;
  CHECK(v*goal>=0&&fabsf(v)<=fabsf(goal)+1e-6f);
  CHECK(fabsf(v)>=fabsf(last)-1e-6f);
  float acc=(v-last)*100;
  max_acc=fmaxf(max_acc,fabsf(acc));
  max_jerk=fmaxf(max_jerk,fabsf(acc-slope)*100);
  last=v;slope=acc;
  if(t-start==200)CHECK(fast?fabsf(v)>.90f*fabsf(goal):fabsf(v)<.55f*fabsf(goal));
  if(t-start==230&&fast){
   printf("EN1 reversal signed %.3f ref230=%.3f mrad max_slope=%.3f max_jerk=%.3f\n",
          (double)goal,1000.*(m.target_position-origin),(double)max_acc,(double)max_jerk);
   CHECK(fabsf((m.target_position-origin)-goal*.154f)<2e-6f);
   CHECK(max_acc<=.6991f&&max_jerk<=11.86f);
  }
 }
}

static void interrupted(unsigned cutoff,int sign){
 DM_Controller m;Motor b;
 uint32_t t=arrive(&m,&b,.065f*sign);
 for(unsigned i=0;i<=cutoff;i++,t+=10){
  pump(&m,&b,t);CHECK(DM_ManualJog(&m,-.065f*sign,t));DM_Poll(&m,t);
 }
 float at=m.servo_velocity,pos=m.target_position;
 CHECK(DM_ReleaseJog(&m,t)&&m.stop_duration_ms==100);
 CHECK(fabsf(m.final_target-pos-.05f*at)<1e-6f);
 float last=fabsf(at);
 for(unsigned i=0;i<55;i++,t+=10){
  pump(&m,&b,t);DM_RenewJogHold(&m,t);DM_Poll(&m,t);
  CHECK(fabsf(m.servo_velocity)<=last+1e-6f);
  CHECK(m.servo_velocity*sign<=0);
  last=fabsf(m.servo_velocity);
 }
 CHECK(m.state==DM_HOLDING&&m.point_arrived&&m.fault==DM_OK);
}
static void varying_period(unsigned stride,int sign){
 DM_Controller m;Motor b;
 uint32_t t=arrive(&m,&b,.065f*sign),start=t;
 pump(&m,&b,t);
 float p=m.feedback.position,v=0;
 uint32_t previous=t;
 for(unsigned i=0;t-start<315u;i++){
  if(i)pump(&m,&b,t);
  CHECK(DM_ManualJog(&m,-.065f*sign,t));DM_Poll(&m,t);
  /* A sequence of individually short polls can still miss the 30 ms
   * transmit deadline. Deliberately exceed it in one negative case. */
  if(stride==31u&&t-previous>DM_MAX_GAP_MS){
   CHECK(m.state==DM_FAULT&&m.fault==DM_LOOP_LATE&&!m.linked_reversal);
   return;
  }
  CHECK(m.state==DM_RUNNING&&m.fault==DM_OK);
  if(m.target_at!=previous){
   float a=fabsf(m.servo_velocity-v)*1000.f/(float)(m.target_at-previous);
   CHECK(a<=.6991f&&fabsf(m.servo_velocity)<=.065001f);
   CHECK(m.servo_velocity*sign<=0&&fabsf(m.servo_velocity)>=fabsf(v)-1e-6f);
   uint32_t elapsed=m.target_at-start;
   if(elapsed>=152u){
    CHECK(fabsf(m.servo_velocity+.065f*sign)<1e-6f);
    CHECK(fabsf((m.target_position-p)+sign*.000065f*(elapsed-76u))<2e-6f);
   }
   previous=m.target_at;v=m.servo_velocity;
  }
  t+=stride==31u?1+(17*i)%30:stride?stride:1+(17*i)%21;
 }
 CHECK(stride!=31u&&!m.linked_reversal);
}
/* Integrate the speed actually held on the CAN wire between packets, not
 * a sum of the continuous reference at sample times. The nominal 10 ms
 * period must follow that reference to 0.09 mrad after the ramp. */
static void held_frames(int sign,unsigned offset,unsigned mode){
 DM_Controller m;Motor b;
 uint32_t t=arrive(&m,&b,-.065f*sign);
 pump(&m,&b,t);DM_RenewJogHold(&m,t);DM_Poll(&m,t);
 CHECK(m.servo_at==t&&m.state==DM_HOLDING&&fabsf(m.servo_velocity)<1e-7f);
 uint32_t base=t,start=t+offset,previous=t;
 float old=0,old_dt=.010f,prior_accel=0,integral=0;
 CHECK(DM_ManualJog(&m,.065f*sign,start)&&m.linked_reversal);
 const float origin=m.target_position;
 for(unsigned i=0;(uint32_t)(t-base)<280u;i++){
  unsigned gap=mode==0?10:mode==1?10+(i*17+offset*5)%21:mode;
  t+=gap;
  pump(&m,&b,t);CHECK(DM_ManualJog(&m,.065f*sign,t));DM_Poll(&m,t);
  CHECK(m.servo_at==t&&m.fault==DM_OK&&m.state==DM_RUNNING);
  float dt=(float)(t-previous)*.001f;
  float speed=m.servo_velocity;
  float accel=(speed-old)/dt,jerk=2.f*(accel-prior_accel)/(dt+old_dt);
  CHECK(sign*speed>=sign*old&&fabsf(speed)<=.065001f);
  CHECK(fabsf(accel)<=.6991f&&fabsf(jerk)<=11.86f);
  integral+=dt*old;
  if(t-start>=160u){
   float goal=.000065f*sign*(float)(t-start-76u);
   CHECK(fabsf(speed-sign*.065f)<1e-6f&&fabsf(m.target_position-origin-goal)<2e-6f);
   CHECK((goal-integral)*sign>=-2.e-6f);
   if(!mode)CHECK(fabsf(integral-goal)<=.00009f);
  }
  previous=t;old=speed;prior_accel=accel;old_dt=dt;
 }
}

static void reject_lost_proof(void){
 DM_Controller base,m;Motor b;
 uint32_t t=arrive(&base,&b,.065f);
 for(unsigned n=0;n<10;n++){
  m=base;
  switch(n){
   case 0:m.point_arrived=false;break;
   case 1:m.last_rx=t-DM_MAX_GAP_MS-1;break;
   case 2:m.servo_velocity=.001f;break;
   case 3:m.feedback.velocity=.01f;break;
   case 4:m.feedback.position+=m.settle_tolerance+.001f;break;
   case 5:m.manual_ms=t-150;break;
   case 6:m.feedback.status=0;break;
   case 7:m.mode_uncertain=true;break;
   case 8:m.have_feedback=false;break;
   case 9:m.manual_cancel=true;break;
  }
  CHECK(!DM_ManualJog(&m,-.065f,t));
  CHECK(m.state==DM_HOLDING&&m.jog_hold&&!m.linked_reversal);
 }
 /* Fresh proof spans wrap, late reversal or a rate change uses the old profile. */
 for(unsigned age=79;age<=80;age++){
  m=base;m.last_rx=7u;m.manual_ms=1u;m.state_at=9u-age;
  CHECK(DM_ManualJog(&m,-.065f,9u)&&m.linked_reversal==(age<80));
 }
 m=base;
 CHECK(DM_ManualJog(&m,-.065f,t)&&m.linked_reversal);
 CHECK(DM_ManualJog(&m,-.035f,t));DM_Poll(&m,t);
 CHECK(!m.linked_reversal);
 DM_Emergency(&m,DM_EMERGENCY,t);
 CHECK(m.state==DM_FAULT&&!m.linked_reversal&&!m.jog_hold);
}
/* A short first press may finish before the drive has been configured.
 * Use real read/write packets and two independent disabled proofs. */
static uint32_t cancelled_start(DM_Controller *m,Motor *b,int sign){
 setup(m,b,3);uint32_t t=prepared(m,b,UINT32_MAX-780u);
 CHECK(DM_ManualJog(m,.065f*sign,t));
 for(unsigned i=0;i<42;i++,t+=2){
  pump(m,b,t);CHECK(DM_ManualJog(m,.065f*sign,t));DM_Poll(m,t);
 }
 CHECK(m->state==DM_PRECHECK||m->state==DM_WAIT_DISABLED);
 b->clock=t;CHECK(DM_CancelManual(m,t));
 for(unsigned i=0;i<80&&m->state!=DM_DONE;i++,t+=2){
  pump(m,b,t);DM_Poll(m,t);
 }
 CHECK(m->state==DM_DONE&&m->manual_cancel&&!m->have_position&&!b->enables);
 CHECK(DM_ManualJog(m,0,t));
 return t;
}

static void retry_check(int sign,unsigned mode,unsigned reg){
 /* 0 matched retry, 1 changed register on initial scan, 2 mismatched second
  * read, 3 release while reading, 4 same sign, 5 stale, 6 dropped reply,
  * 7 normal jog, 8 high speed, 9 missing stationary proof, 10 expired lease. */
 DM_Controller m;Motor b;
 uint32_t t=cancelled_start(&m,&b,sign);
 float v=mode==4?.065f*sign:mode==8?-.35f*sign:-.065f*sign;
 if(mode==5)t+=150;
 if(mode==1){
  switch(reg){
   case 0x16:b.vmax=2.f;break;
   case 3:b.oc=.2f;break;
   case 9:b.timeout=1999;break;
   case 4:b.acc=.02f;break;
   case 5:b.dec=-.02f;break;
   case 6:b.maxspeed=7.f;break;
   case 0x1a:b.speedki=.003f;break;
   case 0x19:b.speedkp=.005f;break;
   case 0x20:b.bw=50;break;
   default:CHECK(false);break;
  }
 }
 unsigned start=b.tail,writes=b.writes;
 CHECK(mode==7?DM_ManualJog(&m,v,t):DM_RetryLinkedJog(&m,v,t));
 bool full=mode==1||mode==4||mode==5||mode==7||mode==8;
 CHECK(m.recheck_jog==(mode==1||!full));
 bool injected=false;
 unsigned stationary=0,reads2=0;
 for(unsigned i=0;i<650&&m.state!=DM_RUNNING&&m.state!=DM_FAULT&&m.state!=DM_DONE;i++,t+=2){
  b.clock=t;
  if(m.recheck_jog&&m.step==18&&m.state==DM_WAIT_DISABLED&&mode==9){
   b.drop_feedback=true;injected=true;
  }
  if(m.recheck_jog&&m.step==18&&m.state==DM_PRECHECK&&m.waiting&&m.request_opcode==0x33){
   reads2++;
   if(m.request_register==reg&&!injected){
    if(mode==2){
     /* Supply a different value on the acknowledged re-read. */
     DM_Frame bad={.id=m.config.master_id,.len=8,.data={1,0,0x33,reg,0,0,0,0}};
     DM_OnFrame(&m,&bad,t);injected=true;break;
    }else if(mode==3){
     CHECK(DM_CancelManual(&m,t));injected=true;
    }else if(mode==6){
     b.head=b.tail;injected=true;
    }else if(mode==10){
     m.manual_ms=t-150;injected=true;
    }
   }
  }
  pump(&m,&b,t);
  if(m.state<=DM_RUNNING&&!m.manual_cancel&&m.state!=DM_FAULT)
   CHECK(DM_ManualJog(&m,v,t));
  DM_Poll(&m,t);
 }
 if(full||mode==0){
  CHECK(m.state==DM_RUNNING&&m.mode_verified&&m.prepared&&b.enables==1);
  CHECK(b.writes-writes==(full?10u:1u)&&reads2==(full?0u:9u));
  for(unsigned i=start;i<b.tail;i++){
   DM_Frame f=b.frame[i];
   if(special(&f)&&f.data[7]==0xfd)stationary++;
   if(f.id==0x7ff&&f.data[2]==0x55){
    CHECK(stationary>=2);
    if(!full)CHECK(f.data[3]==0x0a&&stationary>=4);
    stationary=0;
   }
   if(special(&f)&&f.data[7]==0xfc)CHECK(stationary>=2);
  }
 }else{
  CHECK(injected&&!b.enables&&b.writes==writes&&!b.enabled);
  if(mode==3||mode==10)CHECK(m.state==DM_DONE&&m.manual_cancel);
  else CHECK(m.state==DM_FAULT);
  if(mode==2)CHECK(m.fault==DM_BAD_PARAMETER);
  if(mode==6)CHECK(m.fault==DM_PARAMETER_TIMEOUT);
 }
}
static void test_confirmed_retry(void){
 static const uint8_t regs[]={0x16,3,9,4,5,6,0x1a,0x19,0x20};
 for(int s=-1;s<=1;s+=2)for(unsigned mode=0;mode<=10;mode++){
  unsigned cases=((mode>=1&&mode<=3)||mode==6||mode==10)?sizeof regs:1;
  for(unsigned i=0;i<cases;i++)retry_check(s,mode,regs[i]);
 }
}
int main(void){
 test_confirmed_retry();
 reject_lost_proof();
 for(int s=-1;s<=1;s+=2){
  for(unsigned j=0;j<=DM_MAX_GAP_MS+1u;j++)varying_period(j,s);
  for(unsigned offset=0;offset<10;offset++){
   held_frames(s,offset,0);
   held_frames(s,offset,1);
   for(unsigned period=11;period<=30;period++)held_frames(s,offset,period);
  }
  ramp(.065f*s,-.065f*s,0,true);
  ramp(.065f*s,-.065f*s,50,true);
  ramp(.065f*s,.065f*s,0,false);
  ramp(.065f*s,-.065f*s,250,false);
  ramp(.35f*s,-.35f*s,0,false);
  ramp(.065f*s,-.35f*s,0,false);
  for(unsigned i=0;i<25;i++)interrupted(i,s);
 }
 printf("EN1 fast reversal %u checks, %u failures\n",checks,failures);
 return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

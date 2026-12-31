/* No hardware. Real application plus simulated CAN mailboxes, timers and UART. */
#define CAN_SJW_2TQ 0x01000000u
#define STOP_INTEGRATION_ENTRY lift_stop_integration
#include "test_mechanism_stop_integration.c"
#undef STOP_INTEGRATION_ENTRY

static void boot_idle(void){
 lt_activity=lt_deferred=false;
 setup_start(DM_IDLE,0,false);
 state.armed=false;state.active_axis=255;
 yaw.have_feedback=yaw.armed=yaw.manual=false;
 yaw_probe_seen=true;yaw_probe_at=now;bridge_is_open=true;
 pid_proof_until=now-1u;step_prepared=0;finish_all_tx();last_query=yaw_probe_tx=now;
 diag_speed_valid=diag_pos_valid=3;moving_samples=0;
 for(unsigned i=0;i<2;i++){
  diag_speed_at[i]=diag_pos_at[i]=now;
  diag_speed_rpm10[i]=0;diag_pos_mag[i]=0;
 }
}
static void ask(const char *s){
 app_reply[0]=0;
 assert(Mechanism_Command(s,(unsigned)strlen(s)));
}
static void verify_speed_decoder(void){
 /* Both encodings of zero must stay zero. Exercise all magnitudes for
  * both signs, including values beyond the manual's valid range. */
 for(unsigned neg=0;neg<2;neg++)for(unsigned mag=0;mag<65536;mag++){
  uint8_t raw[5]={0x35,(uint8_t)neg,(uint8_t)(mag>>8),(uint8_t)mag,0x6b};
  int16_t value=31001;
  bool ok=AF_ZdtXReadSpeed(raw,5,&value);
  assert(ok==(mag<=30000u));
  assert(value==(ok?(neg?-(int)mag:(int)mag):31001));
 }
 puts("PASS 131072 signed speed encodings");
}

static int replay_captured_speeds(void){
 /* Replay the owner, age and bytes preserved by each RAM ring. An acknowledged
  * speed request is the only synthesized input to the foreground receiver. */
 now=1000;boot_idle();
 unsigned owner,stamp,age,b[5],counts[2]={0};
 int n;
 while((n=scanf("%u %u %u %x %x %x %x %x",&owner,&stamp,&age,
                &b[0],&b[1],&b[2],&b[3],&b[4]))==8){
  if((owner!=5&&owner!=6)||age>=100)return 2;
  unsigned i=owner-5u;
  CanFrame_t f={.id=owner<<8,.ext=1,.dlc=5};
  for(int j=0;j<5;j++){if(b[j]>255u)return 3;f.data[j]=(uint8_t)b[j];}
  now=stamp;speed_request[i]=now-age;
  speed_waiting[i]=speed_sent[i]=true;
  diag_speed_at[i]=now-1u;
  step_receive(&f,now);
  if(speed_waiting[i]||diag_speed_at[i]!=now||diag_speed_rpm10[i]||moving_samples)return 4;
  /* An unsolicited changed duplicate must never rewrite this sample. */
  f.data[3]=1;
  step_receive(&f,now+1u);
  if(diag_speed_at[i]!=now||diag_speed_rpm10[i]||moving_samples)return 5;
  counts[i]++;
 }
 if(n!=EOF||!counts[0]||!counts[1])return 6;
 printf("PASS archived speed frames ID5=%u ID6=%u\n",counts[0],counts[1]);
 return 0;
}

int main(int argc,char **argv){
 if(argc==2&&!strcmp(argv[1],"--replay"))return replay_captured_speeds();
 if(argc!=1)return 1;
 verify_speed_decoder();
 now=1000;boot_idle();
 assert(mechanism_can2.Init.SyncJumpWidth==CAN_SJW_2TQ&&mechanism_can2.Init.TimeSeg1==CAN_BS1_11TQ&&mechanism_can2.Init.TimeSeg2==CAN_BS2_2TQ&&mechanism_can2.Init.Prescaler==3);
 unsigned initial=sends;
 ask("UL?");
 assert(!strncmp(app_reply,"UL,ok=1,id=0,",13));
 assert(sends==initial&&!state.armed&&!parallel.armed);
 uint32_t last=parallel.last_command;
 ask("ULOG1");assert(!strcmp(app_reply,"UL,ERR\r")&&sends==initial);
 state.armed=true;ask("ULOG");assert(!lt.meta.active&&state.armed);state.armed=false;
 wheel_rpm[0]=1;ask("ULOG");assert(!lt.meta.active);wheel_rpm[0]=0;
 step_prepared=1;ask("ULOG");assert(!lt.meta.active);step_prepared=0;
 diag_speed_at[0]=now-380u;ask("ULOG");assert(!lt.meta.active);diag_speed_at[0]=now;
 pid_proof_until=now+100;ask("ULOG");assert(!lt.meta.active);pid_proof_until=now-1u;
 ask("ULOG");assert(lt.meta.active&&lt.meta.id==1&&sends==initial);
 ask("ULOG");assert(lt.meta.id==1&&!strncmp(app_reply,"UL,ok=0",7));
 now+=8;lt_service(now);assert(sends==initial);
 lt_schedule(0x31,now);used_mailboxes=1;now+=8;lt_service(now);assert(sends==initial);
 used_mailboxes=0;
 for(unsigned i=0;i<12;i++){
  if(i)lt_schedule(0x31,now);
  now+=8;
  lt_service(now);
  assert(sends==initial+i+1);
  CanFrame_t f=last_frame;uint8_t code=f.data[0];
  assert(f.id==0x500&&f.ext&&!f.rtr&&f.dlc==2&&f.data[1]==0x6b);
  assert(code==0x31||code==0x27||code==0x37||code==0x34);
  f.dlc=(code==0x27||code==0x31)?4:7;
  memset(f.data+1,0,7);f.data[f.dlc-1]=0x6b;
  lt_receive(&f,now);assert(lt.meta.received==i);
  finish_all_tx();
  CanFrame_t wrong=f;wrong.id=0x600;lt_receive(&wrong,now);
  wrong=f;wrong.data[wrong.dlc-1]=0;lt_receive(&wrong,now);
  wrong=f;wrong.dlc=2;lt_receive(&wrong,now);
  assert(lt.meta.received==i);
  lt_receive(&f,now+1);lt_receive(&f,now+2);
  assert(lt.meta.received==i+1&&lt.meta.total==i+1&&lt.meta.active);
 }
 assert(!MP_Busy()&&!MP_Fault()&&!step_moving&&!step_prepared&&parallel.last_command==last);
 /* A zero with negative sign must not trigger. Match a single negative LSB. */
 CanFrame_t v={.id=0x500,.ext=1,.dlc=5,.data={0x35,1,0,0,0x6b}};
 speed_request[0]=now;speed_waiting[0]=speed_sent[0]=true;step_receive(&v,now+1);
 assert(!moving_samples&&!lt.meta.trigger&&lt.due_code==0x31);
 now+=5;lt_service(now);finish_all_tx();
 lt_receive(&(CanFrame_t){.id=0x500,.ext=1,.dlc=4,.data={0x31,0x41,0,0x6b}},now+1);
 v.data[3]=1;step_receive(&v,now+2);assert(!moving_samples&&!lt.meta.trigger);
 speed_waiting[0]=true;speed_sent[0]=true;speed_request[0]=now;step_receive(&v,now+3);
 assert(lt.meta.trigger==15&&moving_samples==1&&diag_speed_rpm10[0]==-1);
 assert(!memcmp(lt.samples[14].data,v.data,5)&&lt.samples[14].owner==5&&lt.samples[14].age==3);
 ask("UO?1234");assert(strstr(app_reply,",1,-1,")&&lt.meta.trigger==15);
 bridge_is_open=false;now+=5;lt_service(now);assert(!lt.meta.active&&lt.meta.total==15);
 bridge_is_open=true;ask("ULOG");assert(lt.meta.id==1&&!lt.meta.active);
 /* Preserve an error even if the peripheral recovers before the next PC poll. */
 memset(&lt,0,sizeof lt);boot_idle();ask("ULOG");assert(lt.meta.active);
 can2.ESR=0xff000013u;lt_service(++now);can2.ESR=0;
 assert(!lt.meta.active&&lt.meta.esr==0xff000013u&&lt.meta.esr_at==now);
 assert(MP_LiftTraceUnsafe()&&lt.meta.peak_rec==255&&!lt.meta.peak_tec);
 ask("ULOG");assert(!lt.meta.active&&lt.meta.id==1);
 memset(&lt,0,sizeof lt);now=0xfffffff0u;boot_idle();ask("ULOG");
 assert(lt.meta.active);now+=360;lt_service(now);assert(!lt.meta.active&&MP_LiftTraceUnsafe());
 memset(&lt,0,sizeof lt);boot_idle();ask("ULOG");assert(lt.meta.active);
 lt_schedule(0x31,now);now+=6;lt_service(now);finish_all_tx();now+=24;lt_service(now);
 assert(!lt.meta.active&&MP_LiftTraceUnsafe());
 memset(&lt,0,sizeof lt);boot_idle();ask("ULOG");assert(lt.meta.active);
 ask("ULEND");assert(!lt.meta.active&&!MP_LiftTraceUnsafe());
 ask("ULOG");assert(lt.meta.active&&lt.meta.id==2);
 for(unsigned i=0;i<LT_CAPACITY+5;i++){lt_store(&v,now,now);now++;}
 assert(lt.meta.total==LT_CAPACITY+5&&lt.samples[4].at==now-1);
 /* With a free mailbox the periodic 3C request can still be awaiting its
  * reply. In the real failure this overlapped 31 on the very same tick. */
 memset(&lt,0,sizeof lt);boot_idle();finish_all_tx();
 memset(status_waiting,0,sizeof status_waiting);
 memset(speed_waiting,0,sizeof speed_waiting);
 memset(pos_waiting,0,sizeof pos_waiting);
 current_waiting=false;yaw_probe_waiting=false;have_diag_query=false;diag_query_slot=0;
 for(unsigned i=0;i<2;i++)wheel_at[i]=now;
 ask("ULOG");assert(lt.meta.active);
 lt_mark(now+1u);assert(!lt_free(now));assert(!lt_free(now+2u));assert(lt_free(now+3u));
 lt_schedule(0x31,now);now+=10;unsigned overlap=sends;
 assert(step_query(0,0x3c,now));finish_all_tx();
 lt_service(now);
 assert(sends==overlap+1); /* even after hardware TX completes */
 lt_service(now+3u);assert(sends==overlap+1);
 CanFrame_t ok_status={.id=0x500,.ext=1,.dlc=4,.data={0x3c,3,3,0x6b}};
 step_receive(&ok_status,now+3u);
 now+=5u;lt_service(now);
 assert(sends==overlap+2&&last_frame.data[0]==0x31);
 finish_all_tx();
 MP_Diagnostics view;MP_GetDiagnostics(&view,now);assert(sends==overlap+2);
 last_query=now-25u;query_slot=0;have_service=true;last_service=now;
 now++;MP_Service(now);assert(sends==overlap+2);
 enqueue((CanFrame_t){.id=0x500,.ext=1,.dlc=4,.data={0x31,0x40,0x00,0x6b}});
 now++;MP_Service(now);assert(sends==overlap+2);
 now+=2;MP_Service(now);assert(sends==overlap+3&&last_frame.data[0]==0x3c);
 finish_all_tx();enqueue(ok_status);now++;MP_Service(now);
 now+=2;MP_Service(now);assert(sends==overlap+4&&last_frame.data[0]==0x35);
 finish_all_tx();assert(!MP_QuerySystem(1,now));assert(sends==overlap+4);
 /* Emergency stop always has priority over any new read. */
 assert(step_stop(0)&&last_frame.data[0]==0xfe);finish_all_tx();
 /* Simulate 15 s of busy same-tick callers and 1..3 ms RX latency.
  * No two solicited frames may overlap, even across a timer wrap. */
 memset(&lt,0,sizeof lt);now=0xfffff800u;boot_idle();have_priority_tx=false;
 memset(status_waiting,0,sizeof status_waiting);memset(pos_waiting,0,sizeof pos_waiting);
 memset(speed_waiting,0,sizeof speed_waiting);yaw_probe_waiting=current_waiting=false;
 have_diag_query=have_service=false;
 ask("ULOG");assert(lt.meta.active);
 uint32_t due=0,last_rx=0;unsigned replies=0;sends=0;
 for(unsigned tick=1;tick<=15000;tick++){
  now++;
  if(due&&tick==due){
   CanFrame_t a=last_frame;finish_all_tx();due=0;last_rx=tick;replies++;
   if(a.ext){
    uint8_t op=a.data[0];
    assert((a.id==0x500||a.id==0x600)&&a.dlc==2&&a.data[1]==0x6b);
    memset(a.data+1,0,7);
    if(op==0x3c){a.dlc=4;a.data[1]=a.data[2]=3;}
    else if(op==0x35)a.dlc=5;
    else if(op==0x27||op==0x31)a.dlc=4;
    else {assert(op==0x34||op==0x36||op==0x37);a.dlc=7;}
    a.data[a.dlc-1]=0x6b;
   }else{
    assert(a.id==0x7ff&&a.dlc==4&&a.data[2]==0x33&&a.data[3]==0x0a);
    a.id=0;a.dlc=8;a.data[4]=1;
   }
   enqueue(a);
  }
  unsigned before=sends;
  MP_Service(now);
  if(tick%41u==0)ask("UO?5AB0");
  if(sends!=before){
   assert(!due&&sends==before+1&&(!last_rx||tick-last_rx>=2u));
   due=tick+1+tick%3;
  }
  assert(lt.meta.active&&!MP_Fault()&&!MP_Busy()&&!MP_LiftTraceUnsafe());
  for(unsigned axis=0;axis<2;axis++){
   assert(now-diag_speed_at[axis]<380u&&now-diag_pos_at[axis]<380u);
  }
 }
 assert(replies>1140&&lt.meta.received>=250&&lt.meta.received<=368&&lt.meta.total>535);
 unsigned n31=0,n34=0,n27=0,n37=0,edges=0;
 for(unsigned i=0;i<lt.meta.total;i++){
  LT_Sample x=lt.samples[i];
  if(x.owner==5&&x.data[0]==0x35&&i+1<lt.meta.total){
   LT_Sample y=lt.samples[i+1];
   assert(y.owner==5&&y.data[0]==0x31&&y.at-x.at>=4&&y.at-x.at<=16);edges++;
  }
  if(x.owner==5){
   n31+=x.data[0]==0x31;n34+=x.data[0]==0x34;n27+=x.data[0]==0x27;n37+=x.data[0]==0x37;
  }
 }
 assert(edges>65&&n31>=edges&&n27>60&&n37>60&&n34>60);
 printf("PASS %u serialized CAN2 replies, %lu extra samples\n",replies,(unsigned long)lt.meta.received);
 memset(&lt,0,sizeof lt);now=1000;boot_idle();
 /* The first bus error can precede ULOG (capture sync_final, id=0).
  * ESR then returns to zero. Neither state permits a fresh wheel launch. */
 CanFrame_t drive_frame={.ext=true,.id=0x100,.dlc=7,.data={0xf6,0,0,5,10,0,0x6b}};
 CanFrame_t arm_frame={.ext=true,.id=0x300,.dlc=5,.data={0xf3,0xab,1,0,0x6b}};
 CanFrame_t read_frame={.ext=true,.id=0x300,.dlc=2,.data={0x35,0x6b}};
 CanFrame_t stop_frame={.ext=true,.id=0x300,.dlc=4,.data={0xfe,0x98,0,0x6b}};
 assert(Mechanism_AllowRaw(&arm_frame)&&!MP_LiftTraceUnsafe());
 mechanism_can2.Instance->ESR=0x09000020u;
 assert(!Mechanism_AllowRaw(&drive_frame));
 mechanism_can2.Instance->ESR=0;
 assert(!lt.meta.id&&MP_LiftTraceUnsafe()&&!MP_Fault());
 assert(!Mechanism_AllowRaw(&arm_frame)&&!Mechanism_AllowRaw(&drive_frame));
 assert(Mechanism_AllowRaw(&read_frame)&&Mechanism_AllowRaw(&stop_frame));
 drive_frame.data[3]=0;assert(Mechanism_AllowRaw(&drive_frame));
 ask("ULOG");assert(!lt.meta.active);
 ask("UO?1234");assert(!strncmp(app_reply,"UO,1234,1000,1,",15));
 puts("PASS lift trace");
 return 0;
}

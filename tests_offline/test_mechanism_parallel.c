#include "mechanism_parallel.h"
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
static int16_t sent[3];static unsigned count[3];static bool fail;
static bool output(void *c,unsigned a,int16_t v){(void)c;if(fail)return false;sent[a]=v;count[a]++;return true;}
static void test_release(void){
 for(unsigned hold=40;hold<=1280;hold*=2){
  PV_State s;PV_Init(&s,output,0);assert(PV_Arm(&s,0,7));
  sent[1]=sent[2]=0;
  int16_t q[3]={0,150,-150};uint16_t seq=0;
  for(unsigned t=0;t<hold;t+=5){if(t%40==0)assert(PV_Command(&s,++seq,q,t));PV_Poll(&s,t,7,7);}
  q[1]=q[2]=0;
  for(unsigned t=hold;t<=hold+480;t+=5){
   int16_t lift=sent[1],extend=sent[2];
   if(t%40==0)assert(PV_Command(&s,++seq,q,t));
   PV_Poll(&s,t,7,1);
   assert(!s.fault&&sent[1]>=0&&sent[1]<=lift&&sent[2]<=0&&sent[2]>=extend);
  }
  assert(!sent[1]&&!sent[2]&&s.phase[1]==2&&s.phase[2]==2);
  q[1]=-150;q[2]=150;assert(PV_Command(&s,++seq,q,hold+485));
  PV_Poll(&s,hold+490,7,1);assert(!sent[1]&&!sent[2]&&s.phase[1]==2&&s.phase[2]==2);
  PV_Poll(&s,hold+500,7,7);assert(s.phase[1]==1&&s.phase[2]==1);
 }
}
static void test_coordinated_ramp(void){
 PV_State s;PV_Init(&s,output,0);assert(PV_Arm(&s,0,7));
 int16_t q[3]={0,150,-150};uint16_t seq=0;sent[1]=sent[2]=0;
 for(unsigned t=0;t<1250;t++){
  if(t%40==0)assert(PV_Command(&s,++seq,q,t));
  PV_Poll(&s,t,7,7);
  assert(!s.fault&&sent[1]>=0&&sent[2]<=0);
  assert(sent[1]%10==0&&sent[2]%10==0); /* no sub-resolution impulses */
  if(t%39==26){assert(abs(sent[1]+sent[2])<=10);} /* same progress +/-1 step */
 }
 assert(sent[1]==150&&sent[2]==-150);
}
int main(void){
 test_coordinated_ramp();
 test_release();
 PV_State s;PV_Init(&s,output,0);assert(PV_Arm(&s,0,7));
 int16_t targets[3]={250,250,-250};uint16_t seq=65500;
 for(uint32_t t=0;t<10000;t+=10){
  if(t%40==0)assert(PV_Command(&s,++seq,targets,t));
  PV_Poll(&s,t,7,7);assert(!s.fault);
 }
 assert(s.active==7&&sent[0]>240&&sent[1]>240&&sent[2]<-240);
 targets[1]=0;
 for(uint32_t t=10000;t<12500;t+=10){if(t%40==0)assert(PV_Command(&s,++seq,targets,t));PV_Poll(&s,t,7,7);}
 assert(s.active==5&&sent[1]==0&&sent[0]>240&&sent[2]<-240);
 targets[0]=-250;bool zero_seen=false;
 for(uint32_t t=12500;t<16000;t+=10){
  if(t%40==0)assert(PV_Command(&s,++seq,targets,t));
  PV_Poll(&s,t,7,zero_seen?7:6);
  if(sent[0]==0)zero_seen=true;
  if(sent[0]<0)assert(zero_seen);
 }
 assert(zero_seen&&sent[0]<-240&&s.active==5);
 PV_Poll(&s,s.last_command+150,7,7);assert(s.fault&&!s.armed);
 assert(s.fault_reason==PV_LOOP_LATE&&s.fault_at==s.last_command+150&&s.fault_axis==255);
 for(unsigned i=0;i<3;i++)assert(sent[i]==0);
 /* A filter step is monotone and its continuous derivatives bounded. */
 PV_Filter f={0};float prev=0;
 for(unsigned i=0;i<1000;i++){
  float v=PV_FilterStep(&f,250,.01f,.16f);assert(v>=prev-1e-5f&&v<=250.001f);prev=v;
  assert(fabsf((f.x2-f.x3)/.16f)<=250/.16f+.01f);
  assert(fabsf((f.x1-2*f.x2+f.x3)/(.16f*.16f))<=500/(.16f*.16f)+.1f);
 }
 /* Mailbox pressure must have a bounded retry and preserve failed stop retries. */
 PV_Init(&s,output,0);assert(PV_Arm(&s,0,7));targets[0]=targets[1]=targets[2]=250;seq=0;
 for(uint32_t t=0;t<1000;t+=10){if(t%40==0)assert(PV_Command(&s,++seq,targets,t));PV_Poll(&s,t,7,7);}
 fail=true;
 for(uint32_t t=1000;t<1120&&s.armed;t+=10){if(t%40==0)assert(PV_Command(&s,++seq,targets,t));PV_Poll(&s,t,7,7);}
 assert(s.fault&&!s.armed&&s.pending_stop==7);fail=false;PV_Poll(&s,1130,7,7);
 assert(s.fault_reason==PV_OUTPUT_BLOCKED&&s.fault_axis<3);
 assert(!s.pending_stop&&sent[0]==0&&sent[1]==0&&sent[2]==0);
 assert(PV_Reset(&s)&&s.fault_reason==PV_FAULT_NONE&&s.fault_at==0&&s.fault_axis==255);
 PV_Init(&s,output,0);assert(PV_Arm(&s,0,7));
 {int16_t high[3]={1000,250,-250};assert(PV_Command(&s,1,high,0));
  high[0]=-1000;assert(PV_Command(&s,2,high,1));
  high[0]=1001;assert(!PV_Command(&s,3,high,2));
  high[0]=250;high[1]=251;assert(!PV_Command(&s,3,high,2));
  high[1]=250;high[2]=-251;assert(!PV_Command(&s,3,high,2));}
 PV_Stop(&s,3);assert(!s.fault);assert(PV_Reset(&s));
 assert(PV_Arm(&s,10,7));
 {int16_t one[3]={250,0,0};assert(PV_Command(&s,1,one,10));}
 PV_Poll(&s,20,6,7);assert(s.fault_reason==PV_NOT_READY&&s.fault_axis==0&&s.fault_at==20);
 PV_Poll(&s,1000,7,7);assert(s.fault_at==20);assert(PV_Reset(&s));
 assert(PV_Arm(&s,1000,7));s.last_poll=1140;PV_Poll(&s,1150,7,7);
 assert(s.fault_reason==PV_COMMAND_TIMEOUT&&s.fault_at==1150);
 /* At 0.1 rad/s yaw must release naturally within 1.1s so bounded native
  * settling is observable without a hard stop truncating the final target. */
 PV_Init(&s,output,0);assert(PV_Arm(&s,0,7));seq=0;
 int16_t yaw_only[3]={1000,0,0};
 for(uint32_t t=0;t<3000;t+=5){if(t%40==0){assert(PV_Command(&s,++seq,yaw_only,t));}PV_Poll(&s,t,7,7);}
 assert(sent[0]>=999);yaw_only[0]=0;unsigned release_ms=0;
 for(uint32_t t=3000;t<=4100;t+=5){
  if(t%40==0){assert(PV_Command(&s,++seq,yaw_only,t));}PV_Poll(&s,t,7,7);
  if(sent[0]==0&&!release_ms)release_ms=t-3000;
 }
 assert(release_ms>0&&release_ms<=1100&&!s.fault);
 /* Reference metrics use the shipped C filter, not a second implementation. */
 for(unsigned axis=0;axis<3;axis++){
  float tau=axis==0?.08f:axis==2?.12f:.16f,scale=axis==0?.0001f:.01f;
  PV_Filter g={0};float peak_a=0,peak_j=0;unsigned t95=0;
  for(unsigned ms=1;ms<=3000;ms++){
   float target=axis==0?1000:250;
   PV_FilterStep(&g,target,.001f,tau);
   float a=fabsf((g.x2-g.x3)/tau)*scale;
   float j=fabsf((g.x1-2*g.x2+g.x3)/(tau*tau))*scale;
   if(a>peak_a)peak_a=a;
   if(j>peak_j)peak_j=j;
   if(!t95&&g.x3>=(axis==0?950:237.5f))t95=ms;
  }
  if(axis==0)assert(peak_a<.4f&&t95<=510);
  printf("METRIC axis=%u tau_s=%.2f target=%.4f peak_accel=%.6f peak_jerk=%.6f t95_ms=%u stop_reference_travel=%.6f\n",axis,tau,(axis==0?1000:250)*scale,peak_a,peak_j,t95,3*tau*(axis==0?1000:250)*scale);
 }
 puts("PASS parallel: three axes, independent stop, reversal proof, wrap, watchdog, smooth derivatives");return 0;
}

#include "mechanism_parallel.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static int16_t sent[3];static unsigned count[3];static bool fail;
static bool output(void *c,unsigned a,int16_t v){(void)c;if(fail)return false;sent[a]=v;count[a]++;return true;}
int main(void){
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
 assert(!s.pending_stop&&sent[0]==0&&sent[1]==0&&sent[2]==0);
 /* Reference metrics use the shipped C filter, not a second implementation. */
 for(unsigned axis=0;axis<3;axis++){
  float tau=axis==2?.12f:.16f,scale=axis==0?.0001f:.01f;
  PV_Filter g={0};float peak_a=0,peak_j=0;unsigned t95=0;
  for(unsigned ms=1;ms<=3000;ms++){
   PV_FilterStep(&g,250,.001f,tau);
   float a=fabsf((g.x2-g.x3)/tau)*scale;
   float j=fabsf((g.x1-2*g.x2+g.x3)/(tau*tau))*scale;
   if(a>peak_a)peak_a=a;
   if(j>peak_j)peak_j=j;
   if(!t95&&g.x3>=237.5f)t95=ms;
  }
  printf("METRIC axis=%u tau_s=%.2f target=%.4f peak_accel=%.6f peak_jerk=%.6f t95_ms=%u stop_reference_travel=%.6f\n",axis,tau,250*scale,peak_a,peak_j,t95,3*tau*250*scale);
 }
 puts("PASS parallel: three axes, independent stop, reversal proof, wrap, watchdog, smooth derivatives");return 0;
}

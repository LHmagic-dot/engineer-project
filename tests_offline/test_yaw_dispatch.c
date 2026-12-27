/* Exercise the 13 ms rotation at all phases, including a target that goes
 * away before proof, an interrupted hold and an output failure. */
#include "mechanism_parallel.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
typedef struct {
 unsigned now,called[3],last_at[3],fail;
 int last[3];
} Bus;

static bool send(void *context,unsigned a,int16_t v){
 Bus *b=context;
 assert(a<3);
 if(!a&&b->fail&&v<0)return false;
 if(a&&v){
  /* K/L remain in their original slots while J stops and reverses. */
  assert((b->now%39u)==13u*a);
  if(b->called[a])assert(b->now-b->last_at[a]==39u);
 }
 b->last_at[a]=b->now;b->last[a]=v;b->called[a]++;
 return true;
}
static void edge(unsigned offset,unsigned scenario){
 Bus b={0};
 PV_State s;
 uint32_t origin=UINT32_MAX-160u;
 PV_Init(&s,send,&b);assert(PV_Arm(&s,origin,7));
 s.linked_jog=scenario!=5;
 unsigned stop=120+offset,proof=stop+304;
 int16_t goal[3]={650,130,-130};
 unsigned seq=0;
 for(unsigned i=0;i<proof+105;i++){
  b.now=i;
  if(i==stop)goal[0]=scenario==1?-650:0;
  if(i==stop+70)goal[0]=scenario==4?0:-650;
  if(i==proof-1&&scenario==2)goal[0]=0;
  if(i==proof+1&&scenario==4)goal[0]=-650;
  if(i%60==0||i==stop||i==stop+70||i==proof-1||i==proof+1)
   assert(PV_Command(&s,(uint16_t)++seq,goal,origin+i));
  if(i==stop&&scenario!=5)assert(!b.last[MR_YAW]&&s.phase[MR_YAW]==2);
  s.yaw_holding=i>=proof&&scenario!=5;
  bool disturbed=scenario==4&&i>proof&&i<proof+55;
  bool proved=i>=proof&&!disturbed;
  if(i>=proof&&scenario==3)b.fail=1;
  PV_Poll(&s,origin+i,7,proved?1:0);
  if(scenario==3&&i>=proof+50){
   assert(s.fault&&s.fault_axis==MR_YAW&&s.fault_reason==PV_OUTPUT_BLOCKED);
   assert(!s.armed);return;
  }
  assert(s.armed&&!s.fault);
  if(scenario==5){
   if(i==stop&&i%39)assert(b.last[0]==650); /* non-UBH unchanged */
   continue;
  }
  if(i>=stop&&i<proof)assert(!b.last[0]&&s.phase[0]==2);
  if(i>=proof){
   if(scenario==2||scenario==3||disturbed)assert(!b.last[0]);
   else if(scenario!=4)assert(b.last[0]==-650);
  }
 }
 assert(b.called[1]>10&&b.called[2]>10);
 if(scenario!=2)assert(b.last[0]==-650);
}
int main(void){
 for(unsigned i=0;i<39;i++)for(unsigned j=0;j<6;j++)edge(i,j);
 puts("EN1 yaw scheduling: 234 phase/edge combinations passed");
 return 0;
}

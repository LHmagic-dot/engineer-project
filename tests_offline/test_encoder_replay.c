#include "encoder_replay_fixture.h"
int main(void){
 FILE *csv=fopen("validation_manual_20261226/events.csv","r");
 check(csv);
 char line[96],op[3];
 check(fgets(line,sizeof line,csv));
 unsigned leg=0,events=0;
 int ms=0;
 while(fgets(line,sizeof line,csv)){
  unsigned id,nr;int at,value;
  check(sscanf(line,"%u,%d,%u,%2[A-Z0-9],%d",&nr,&at,&id,op,&value)==5);
  check((!strcmp(op,"PE")&&id==0)||(id>=1&&id<=4));
  if(nr!=leg){
   if(leg)check(MP_ChassisStill(tick)&&!CanBridge_WheelTimeoutMask());
   check(nr==leg+1);leg=nr;ms=at;
   tick=UINT32_MAX-1400u;sent=0;OpsPort_Init();CanBridge_Init();Slcan_Init();Replay_ResetWheels();
   check(CanBridge_Open());
  }
  check(at>=ms&&at-ms<200);
  while(ms<at){check(!check_link(leg,ms));tick++;ms++;}
  CanBridge_NoteHostActivity();check(!can_event(id,op,value,14u));events++;
 }
 fclose(csv);
 check(leg==19&&events==7539&&MP_ChassisStill(tick));
 check(!CanBridge_OpsTrip()&&!CanBridge_WheelTimeoutMask());
 /* Missing or unexpected feedback is still rejected. */
 tick+=301;check(!MP_ChassisLinked(tick)&&!OpsPort_DriveReady(tick));
 for(unsigned i=1;i<=4;i++)check(!can_event(i,"35",i==2?6:0,14u));
 check(!MP_ChassisLinked(tick)&&!MP_ChassisStill(tick));
 printf("PASS EN1 recorded replay: %u legs, %u bus events, %u renewals, %u ms linked checks\n",leg,events,renewals,checked);
 return 0;
}

/* Replay measured PC event times through the real STM32 gates and MP.
 * No motor, serial, driver library, sensor, or USB device is opened. */
#define TEST_OPS_PIPELINE
#include "test_nav_can.c"
#include "../Core/Src/encoder_port.c"
#include "mechanism_port.h"

void Replay_ResetWheels(void);
static unsigned checked,renewals;
static int can_event(unsigned id,const char *op,int value){
 CanFrame_t f={.id=id<<8,.ext=1,.dlc=7,.received_ms=tick};
 unsigned mag=(unsigned)abs(value);
 if(!strcmp(op,"PE")){
  char poll[10];snprintf(poll,sizeof poll,"PE%04X\r",(unsigned)(uint16_t)value);
  command(poll);check(!strncmp(reply,"EN1,",4));renewals++;
 }else if(!strcmp(op,"35")){
  f.dlc=5;f.data[0]=0x35;f.data[1]=value<0;f.data[2]=(uint8_t)(mag>>8);
  f.data[3]=(uint8_t)mag;f.data[4]=0x6b;
  MP_OnCan(&f,tick);
 }else if(!strcmp(op,"36")){
  uint8_t d[7]={0x36,value<0,mag>>24,mag>>16,mag>>8,mag,0x6b};
  OpsPort_Position(id,d,tick);
 }else if(!strcmp(op,"3C")){
  uint8_t d[4]={0x3c,mag>>8,mag,0x6b};
  EncoderPort_Observe(id,d,4,tick);
 }else{
  if(!strcmp(op,"F6")){
   check(mag<=14u);
   f.data[0]=0xf6;f.data[1]=value<0;f.data[3]=(uint8_t)mag;f.data[4]=10;f.data[6]=0x6b;
  }else{
   check(!strcmp(op,"FE"));f.dlc=4;f.data[0]=0xfe;f.data[1]=0x98;f.data[3]=0x6b;
  }
  sent=0;check(CanBridge_Send(&f));CanBridge_Service();check(sent==1);
 }
 return 0;
}
static int check_link(unsigned leg,int ms){
 OpsPort_Service();CanBridge_Service();
 if(ms>=0){
  if(!MP_ChassisLinked(tick)||!OpsPort_DriveReady(tick)){
   MP_ChassisIssue cause=MP_LastChassisIssue();
   fprintf(stderr,"leg=%u t=%d ready=%u linked=%s\n",leg,ms,OpsPort_DriveReady(tick),
           cause.why?cause.why:"OK");
   return 1;
  }
  checked++;
 }
 return 0;
}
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
  CanBridge_NoteHostActivity();check(!can_event(id,op,value));events++;
 }
 fclose(csv);
 check(leg==19&&events==7539&&MP_ChassisStill(tick));
 check(!CanBridge_OpsTrip()&&!CanBridge_WheelTimeoutMask());
 /* Missing or unexpected feedback is still rejected. */
 tick+=301;check(!MP_ChassisLinked(tick)&&!OpsPort_DriveReady(tick));
 for(unsigned i=1;i<=4;i++)check(!can_event(i,"35",i==2?6:0));
 check(!MP_ChassisLinked(tick)&&!MP_ChassisStill(tick));
 printf("PASS EN1 recorded replay: %u legs, %u bus events, %u renewals, %u ms linked checks\n",leg,events,renewals,checked);
 return 0;
}

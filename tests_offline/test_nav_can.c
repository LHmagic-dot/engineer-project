/* Exercise the real bridge with HAL stubs. No hardware or serial ports. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define __MAIN_H
#define __CAN_H__
typedef struct {uint32_t ESR, MSR;} FakeRegisters;
typedef struct {FakeRegisters *Instance;} CAN_HandleTypeDef;
typedef struct {int unused;} UART_HandleTypeDef;
typedef struct {
 uint32_t FilterBank,FilterMode,FilterScale,FilterIdHigh,FilterIdLow,
 FilterMaskIdHigh,FilterMaskIdLow,FilterFIFOAssignment,FilterActivation,SlaveStartFilterBank;
} CAN_FilterTypeDef;
typedef struct {uint32_t IDE,StdId,ExtId,RTR,DLC,TransmitGlobalTime;} CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
#define HAL_OK 0
#define CAN_TX_MAILBOX0 1u
#define CAN_TX_MAILBOX1 2u
#define CAN_TX_MAILBOX2 4u
#define CAN_FILTERMODE_IDMASK 0
#define CAN_FILTERSCALE_32BIT 0
#define CAN_FILTER_FIFO0 0
#define CAN_FILTER_ENABLE 1
#define CAN_IT_RX_FIFO0_MSG_PENDING 1
#define CAN_IT_RX_FIFO0_OVERRUN 2
#define CAN_IT_TX_MAILBOX_EMPTY 4
#define CAN_ID_EXT 1
#define CAN_ID_STD 0
#define CAN_RTR_REMOTE 1
#define CAN_RTR_DATA 0
#define CAN_RX_FIFO0 0
#define DISABLE 0
#include "can_bridge.h"
CAN_HandleTypeDef hcan1;
static uint32_t tick;static unsigned sent,observed,pending;
static CanFrame_t sent_frames[100];
static bool advance_tick;
uint32_t HAL_GetTick(void){return advance_tick ? tick++ : tick;}
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,CAN_FilterTypeDef *f){(void)h;(void)f;return HAL_OK;}
int HAL_CAN_Start(CAN_HandleTypeDef *h){(void)h;return HAL_OK;}
int HAL_CAN_Stop(CAN_HandleTypeDef *h){(void)h;return HAL_OK;}
int HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h,uint32_t n){(void)h;(void)n;return HAL_OK;}
int HAL_CAN_DeactivateNotification(CAN_HandleTypeDef *h,uint32_t n){(void)h;(void)n;return HAL_OK;}
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h,uint32_t n){(void)h;(void)n;return HAL_OK;}
int HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *h,uint32_t n){(void)h;(void)n;return 0;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h){(void)h;return 3;}
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *hdr,uint8_t *d,uint32_t *mb){
 (void)h;*mb=CAN_TX_MAILBOX0;if(sent>=100)exit(2);
 sent_frames[sent]=(CanFrame_t){.id=hdr->ExtId,.ext=1,.dlc=(uint8_t)hdr->DLC};
 memcpy(sent_frames[sent++].data,d,hdr->DLC);return HAL_OK;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h,uint32_t n){(void)h;(void)n;return pending;}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t n,CAN_RxHeaderTypeDef *hdr,uint8_t *d){
 (void)h;(void)n;*hdr=(CAN_RxHeaderTypeDef){.IDE=CAN_ID_EXT,.ExtId=0x200,.DLC=7};
 uint8_t f[8]={0x36,0,0,0,0,1,0x6b,0};memcpy(d,f,8);pending--;return HAL_OK;
}
void NavIo_OnCanRx(uint32_t id,uint8_t ext,uint8_t rtr,uint8_t dlc,const uint8_t *d,uint32_t now){
 (void)now;if(id==0x200&&ext&&!rtr&&dlc==7&&d[0]==0x36)observed++;
}
#include "../Core/Src/can_bridge.c"
#define check(x) do{if(!(x)){fprintf(stderr,"FAIL %d: %s\n",__LINE__,#x);return 1;}}while(0)
#define CAN_ESR_EWGF 1u
#define CAN_ESR_EPVF 2u
#include "../Core/Src/slcan.c"
static const char *input="";
static char reply[512];
static unsigned used, previews;
static bool blocked;
#ifndef TEST_OPS_PIPELINE
static unsigned ops_mask,ops_print,ops_reply;
static bool ops_ready=true;
bool OpsPort_DriveReady(uint32_t now){(void)now;return ops_ready;}
void OpsPort_NewSession(void){}
void OpsPort_Wheel(unsigned a,unsigned rpm,uint32_t at){
 if(a>=1 && a<=4 && rpm==0 && at==123)ops_mask|=1u<<a;
}
void OpsPort_Position(unsigned a,const uint8_t p[7],uint32_t t){(void)a;(void)p;(void)t;}
void OpsPort_Print(void){ops_print++;}
void OpsPort_Reply(uint16_t token){ops_reply=token;}
#endif
void App_ReportTask(void){previews++;}
#ifndef TEST_LINKED_PLANT
bool Mechanism_Command(const char *s,unsigned n){(void)s;(void)n;return false;}
void Mechanism_Stop(void){}
void Mechanism_OnCan(const CanFrame_t *f){(void)f;}
bool Mechanism_AllowRaw(const CanFrame_t *f){(void)f;return true;}
#endif
const PiLink_Stats_t *PiLink_Stats(void){static PiLink_Stats_t p;return &p;}
const UartIo_Stats_t *UartIo_Stats(void){static UartIo_Stats_t u;return &u;}
bool Uart1_ReadByte(uint8_t *b){if(!*input)return false;*b=(uint8_t)*input++;return true;}
bool Uart1_Write(const void *p,uint32_t n){
 if(blocked || n>=sizeof reply-used)return false;
 memcpy(reply+used,p,n);used+=n;reply[used]=0;return true;
}
void Uart1_Puts(const char *s){(void)Uart1_Write(s,(uint32_t)strlen(s));}
static void command(const char *s){input=s;used=0;reply[0]=0;Slcan_Service();}
#ifndef TEST_OPS_PIPELINE
static int test_ops_stop(void){
 const CanFrame_t move={.id=0x200,.ext=1,.dlc=7,.data={0xf6,0,0,20,10,0,0x6b}};
 CanFrame_t zero=move, second=move;zero.data[3]=0;second.id=0x300;
 tick=0;sent=0;CanBridge_Init();Slcan_Init();check(CanBridge_Open());
 ops_ready=false;check(!CanBridge_Send(&move));check(CanBridge_Send(&zero));
 command("T000002007F60000140A006B\r");check(strstr(reply,"W,OPS"));
 CanBridge_Service();check(sent==1 && sent_frames[0].data[3]==0);
 ops_ready=true;check(CanBridge_Send(&move));CanBridge_Service();
 check(sent==2 && sent_frames[1].data[3]==20);
 check(CanBridge_Send(&second));
 ops_ready=false;CanBridge_NoteHostActivity();CanBridge_Service();
 check(sent==4 && sent_frames[2].data[0]==0xfe && sent_frames[3].data[0]==0xfe);
 check(CanBridge_WheelTimeoutMask()==12 && CanBridge_OpsTrip());
 command("");check(strstr(reply,"W,OPS_LOCK"));
 ops_ready=true;check(!CanBridge_Send(&move) && CanBridge_Send(&zero));
 check(CanBridge_Open() && !CanBridge_Send(&move));
 advance_tick=true;CanBridge_Close();advance_tick=false;
 check(CanBridge_Open() && !CanBridge_OpsTrip() && CanBridge_Send(&move));
 ops_ready=false;CanBridge_Service();check(CanBridge_OpsTrip());
 ops_ready=true;CanBridge_Init();
 puts("PASS OP2 required: no start, zero allowed, queued + active wheels stopped, latched until reconnect");
 return 0;
}
static int test_wire_timeout(void){
 static FakeRegisters registers;
 hcan1.Instance=&registers;
 const char *speed="T000002007F60000140A006B\r";
 tick=0;sent=0;CanBridge_Init();Slcan_Init();command("O\r");check(CanBridge_IsOpen());
 command(speed);CanBridge_Service();check(sent==1 && sent_frames[0].data[0]==0xf6);
 check(CanBridge_RecentWheelMask(0)==4);check(CanBridge_RecentWheelMask(499)==4);
 tick=499;command("Q?\rQ?X\r\rU?\r");check(previews==1);
 tick=500;check(!CanBridge_RecentWheelMask(tick));command("\r");CanBridge_Service();check(sent==2 && sent_frames[1].data[0]==0xfe);
 blocked=true;command("");check(!used);blocked=false;command("");check(!strcmp(reply,"W,TIMEOUT\r"));
 command("");check(!used);
 command("E\r");check(strstr(reply,",WEXP=00000004,"));
 command("Cjunk\rOjunk\r");check(CanBridge_WheelTimeoutMask()==4);
 command(speed);CanBridge_Service();check(sent==2 && strstr(reply,"W,TIMEOUT"));
 advance_tick=true;command("C\rS6\rO\r");advance_tick=false;
 check(!CanBridge_WheelTimeoutMask() && !strcmp(reply,"\r\r\r"));
 command(speed);CanBridge_Service();check(sent==3 && sent_frames[2].data[0]==0xf6);
 puts("PASS: SLCAN expiry, backpressure retry, Q?, WEXP and explicit channel recovery");
 return 0;
}
static int test_command_deadline(void){
 /* Queries and other wheels are still alive when wheel 2 loses its stream. */
 const CanFrame_t speed={.id=0x200,.ext=1,.dlc=7,.data={0xf6,0,0,20,10,0,0x6b}};
 CanFrame_t other=speed;other.id=0x400;
 const CanFrame_t query={.id=0x200,.ext=1,.dlc=2,.data={0x35,0x6b}};
 CanFrame_t zero=speed;zero.data[3]=0;
 tick=UINT32_MAX-250u;sent=0;CanBridge_Init();check(CanBridge_Open());
 check(CanBridge_Send(&speed));check(CanBridge_Send(&other));CanBridge_Service();
 tick+=499u;CanBridge_NoteHostActivity();check(CanBridge_Send(&query));check(CanBridge_Send(&other));
 CanBridge_Service();check(sent==4 && !CanBridge_Stats()->failsafe_count);
 tick++;CanBridge_NoteHostActivity();CanBridge_Service();CanBridge_Service();
 check(CanBridge_Stats()->failsafe_count==1 && sent==6);
 check(sent_frames[4].id==0x200 && sent_frames[5].id==0x400);
 check(sent_frames[4].data[0]==0xfe && sent_frames[5].data[0]==0xfe);
 check(CanBridge_WheelTimeoutMask()==4u);
 check(CanBridge_Open() && !CanBridge_Send(&other)); /* idempotent O cannot clear */
 check(CanBridge_Send(&query) && CanBridge_Send(&zero));CanBridge_Service();
 /* The old queued command must never be dispatched on late service, even
    when a newer zero is waiting behind it. */
 CanBridge_Init();check(CanBridge_Open());sent=0;
 check(CanBridge_Send(&speed));check(CanBridge_Send(&zero));
 tick+=500;CanBridge_NoteHostActivity();CanBridge_Service();CanBridge_Service();
 check(sent==1 && sent_frames[0].data[0]==0xfe);
 /* Even a newer refresh must not release an aged queued frame. */
 CanBridge_Init();check(CanBridge_Open());sent=0;
 check(CanBridge_Send(&speed));tick+=450;check(CanBridge_Send(&speed));
 tick+=50;CanBridge_NoteHostActivity();CanBridge_Service();
 check(sent==1 && sent_frames[0].data[0]==0xfe && CanBridge_WheelTimeoutMask()==4);
 /* A zero followed by a restart in the same queue keeps its own deadline. */
 CanBridge_Init();check(CanBridge_Open());sent=0;
 check(CanBridge_Send(&speed));check(CanBridge_Send(&zero));check(CanBridge_Send(&speed));
 CanBridge_Service();tick+=499;CanBridge_NoteHostActivity();
 CanFrame_t malformed=speed;malformed.data[6]=0;check(!CanBridge_Send(&malformed));
 tick++;CanBridge_Service();
 check(sent==4 && sent_frames[3].data[0]==0xfe);
 /* A normal, dispatched zero cancels the lease. */
 CanBridge_Init();check(CanBridge_Open());sent=0;
 check(CanBridge_Send(&speed));CanBridge_Service();
 tick+=450;check(CanBridge_Send(&speed));CanBridge_Service();
 tick+=499;CanBridge_NoteHostActivity();check(CanBridge_Send(&zero));CanBridge_Service();
 tick+=501;CanBridge_Service();check(sent==3 && !CanBridge_Stats()->failsafe_count);
 /* A command arriving on the deadline cannot rehabilitate a stale queue. */
 CanBridge_Init();check(CanBridge_Open());sent=0;
 check(CanBridge_Send(&speed));tick+=500;CanBridge_NoteHostActivity();
 check(!CanBridge_Send(&speed));CanBridge_Service();CanBridge_Service();
 check(sent==1 && sent_frames[0].data[0]==0xfe);
 puts("PASS: per-wheel command expiry, unrelated traffic, pending zero, late renewal and tick wrap");
 return 0;
}
static int test_braking(void){
 CanFrame_t speed={.id=0x200,.ext=1,.dlc=7,.data={0xf6,0,0,120,10,0,0x6b}};
 CanFrame_t zero=speed;zero.data[3]=0;
 for(unsigned trial=0;trial<5;trial++){
  sent=0;tick=0xffffff00u;CanBridge_Init();check(CanBridge_Open());
  check(CanBridge_Send(&zero));CanBridge_Service();
  CanBridge_ObserveWheelSpeed(2,60,0,tick+1);check(!CanBridge_BrakingWheelMask(tick+1));
  tick+=10;check(CanBridge_Send(&speed));CanBridge_Service();
  tick+=80;check(CanBridge_Send(&zero));check(!CanBridge_BrakingWheelMask(tick));CanBridge_Service();
  uint32_t start=tick;
  /* Recorded forward 120 RPM request, including feedback ripple near zero. */
  const int rpm[]={74,67,56,57,44,33,30,13,15,8,-4,0,0};
  for(unsigned j=0;j<13;j++){
   tick=start+50+100*j;CanBridge_NoteHostActivity();
   if(j<=3||j==8){check(CanBridge_Send(&zero));CanBridge_Service();}
   int v=trial==1?74:trial==2&&j>=4?-40:trial==3&&j>5?33:trial==4&&j>=9?4:rpm[j];
   CanBridge_ObserveWheelSpeed(2,(uint16_t)abs(v),v<0,tick);
   if(j==4){check(!CanBridge_RecentWheelMask(tick));check(!CanBridge_WheelTimeoutMask());
    check(CanBridge_BrakingWheelMask(tick)==((trial==1||trial==2)?0:4));}
   if(!trial&&j>=4&&j<12)check(CanBridge_BrakingWheelMask(tick)==4);
  }
  if(trial==4)check(!CanBridge_BrakingWheelMask(start+1486));
  check(!CanBridge_BrakingWheelMask(start+1500));
  check(CanBridge_Send(&zero));CanBridge_Service();check(!CanBridge_BrakingWheelMask(tick));
 }
 /* ID2 on the floor: 3 zeros followed by a single opposite 1 RPM report.
  * Never admit a second consecutive nonzero, a larger rebound or stale data. */
 for(unsigned trial=0;trial<4;trial++){
  sent=0;tick=0;CanBridge_Init();check(CanBridge_Open());
  check(CanBridge_Send(&speed));CanBridge_Service();
  tick=90;check(CanBridge_Send(&zero));CanBridge_Service();
  const int trace[]={-76,-57,-55,-51,-35,-33,-20,-17,-5,0,0,0,1};
  for(unsigned j=0;j<13;j++){
   tick=180+100*j;CanBridge_NoteHostActivity();
   int value=trace[j]+(j==12&&trial==2);
   CanBridge_ObserveWheelSpeed(2,abs(value),value<0,tick);
   if(j>=4&&j<9)check(CanBridge_BrakingWheelMask(tick)==4);
  }
  check(CanBridge_BrakingWheelMask(tick)==(trial==2?0:4));
  if(trial==3)check(!CanBridge_BrakingWheelMask(tick+150));
  else{
   CanBridge_ObserveWheelSpeed(2,trial==1,0,tick+100);
   check(!CanBridge_BrakingWheelMask(tick+100));
   CanBridge_ObserveWheelSpeed(2,1,0,tick+200);
   check(!CanBridge_BrakingWheelMask(tick+200));
  }
 }
 /* Low speed release. FE follows two measured zeros. Neither FE nor
  * repeated zero may renew the allowance or mask sustained movement. */
 for(unsigned trial=0;trial<9;trial++){
  CanFrame_t fe={.id=0x200,.ext=1,.dlc=4,.data={0xfe,0x98,0,0x6b}};
  sent=0;tick=0;CanBridge_Init();check(CanBridge_Open());
  if(trial!=6){check(CanBridge_Send(&speed));CanBridge_Service();}
  tick=50;check(CanBridge_Send(&zero));CanBridge_Service();
  for(tick=100;tick<=500;tick+=100){
   CanBridge_NoteHostActivity();
   unsigned rpm=trial==7?3:trial==8?0:tick==100?8:tick==200?4:0;
   CanBridge_ObserveWheelSpeed(2,rpm,0,tick);
   if(tick==400&&trial!=5){check(CanBridge_Send(&fe));CanBridge_Service();}
  }
  if(trial==4){
   for(tick=600;tick<=900;tick+=100){
    CanBridge_ObserveWheelSpeed(2,0,0,tick);
    check(CanBridge_Send(&fe));CanBridge_Service();
   }
   tick=950;CanBridge_ObserveWheelSpeed(2,1,0,tick);
   check(!CanBridge_BrakingWheelMask(tick));continue;
  }
  tick=602;CanBridge_ObserveWheelSpeed(2,trial==2?2:1,0,tick);
  check(CanBridge_BrakingWheelMask(tick)==((trial==2||trial==6||trial==7)?0:4));
  if(trial==3)check(!CanBridge_BrakingWheelMask(tick+150));
  else{
   CanBridge_ObserveWheelSpeed(2,trial==1?1:0,0,tick+100);
   check(!CanBridge_BrakingWheelMask(tick+100));
   CanBridge_ObserveWheelSpeed(2,1,0,tick+200);
   check(!CanBridge_BrakingWheelMask(tick+200));
  }
 }
 /* Synthetic full-speed trace, followed by interrupted braking. */
 for(unsigned end=0;end<5;end++){
  sent=0;tick=0;CanBridge_Init();check(CanBridge_Open());
  check(CanBridge_Send(&speed));CanBridge_Service();
  tick=90;check(CanBridge_Send(&zero));CanBridge_Service();
  for(unsigned j=0;j<14;j++){
   tick=140+j*100;CanBridge_NoteHostActivity();
   CanBridge_ObserveWheelSpeed(2,120-8*j,true,tick);
   if(j>=4)check(CanBridge_BrakingWheelMask(tick)==4);
  }
  if(end==0){check(CanBridge_Send(&speed));CanBridge_Service();}
  if(end==1){check(CanBridge_PriorityStopWheels());CanBridge_Service();}
  if(end==2){advance_tick=true;CanBridge_Close();advance_tick=false;check(CanBridge_Open());}
  if(end==3){tick+=300;CanBridge_ObserveWheelSpeed(2,3,true,tick);}
  if(end==4){tick+=100;CanBridge_ObserveWheelSpeed(2,0,true,tick);tick+=100;CanBridge_ObserveWheelSpeed(2,0,true,tick);}
  check(!CanBridge_BrakingWheelMask(tick));
 }
 puts("PASS: explicit zero, measured deceleration, rollover, stall, reversal, repeated zero, interruption and expiry");
 return 0;
}
int main(void){
 CanBridge_Init();Slcan_Init();
 for(unsigned k=1;k<=4;k++) CanBridge_ObserveWheelSpeed(k,0,false,123);
 check(ops_mask==30);
 command("L?\r");check(!strcmp(reply,"LOPS2G\r"));
 command("P?\r");check(ops_print==1 && sent==0);
 command("P2BEEF\r");check(ops_reply==0xbeef && sent==0);
 command("P2xx00\r");check(ops_reply==0xbeef && !CanBridge_IsOpen() && sent==0);
 tick=0;CanBridge_Init();check(!CanBridge_SendReadRequest(2));check(CanBridge_Open());
 check(!CanBridge_SendReadRequest(0));check(!CanBridge_SendReadRequest(5));
 CanFrame_t speed={.id=0x200,.ext=1,.dlc=7,.data={0xf6,0,0,20,10,0,0x6b}};
 check(CanBridge_Send(&speed));check(!CanBridge_SendReadRequest(2));CanBridge_Service();
 check(sent==1 && sent_frames[0].data[0]==0xf6);
 tick=400;check(CanBridge_SendReadRequest(2));CanBridge_Service();
 check(sent==2 && sent_frames[1].dlc==2 && sent_frames[1].data[0]==0x36);
 tick=501;check(!CanBridge_SendReadRequest(2));CanBridge_Service();CanBridge_Service();
 check(CanBridge_Stats()->failsafe_count==1);
 check(sent==3 && sent_frames[2].data[0]==0xfe && sent_frames[2].data[1]==0x98);
 pending=100;HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
 check(observed==100 && CanBridge_Stats()->rx_dropped>0);
 tick=1000;CanBridge_Init();check(CanBridge_Open());unsigned before=sent;
 tick=1499;check(CanBridge_SendReadRequest(2));
 tick=1501;CanBridge_Service();check(sent==before);
 /* Bounded four-wheel volatile PID presets: no raw write access, exact wire bytes. */
 CanBridge_Init();check(!CanBridge_SetWheelKi(10));check(CanBridge_Open());
 check(!CanBridge_SetWheelKi(0));check(!CanBridge_SetWheelKi(11));
 unsigned pid_before=sent;check(CanBridge_SetWheelKi(10));check(!CanBridge_SetWheelKi(20));
 CanBridge_Service();check(sent==pid_before+12);
 for(unsigned a=1;a<=4;a++){
  uint8_t raw[16];unsigned used=0;
  for(unsigned packet=0;packet<3;packet++){
   CanFrame_t *f=&sent_frames[pid_before+(a-1)*3+packet];
   check(f->id==((a<<8)|packet)&&f->data[0]==0x4a);
   for(unsigned j=1;j<f->dlc;j++)raw[used++]=f->data[j];
  }
  const uint8_t expected[]={0xc3,0,0,0,0x46,0x50,0,0,0,10,0,0x0f,0xa0,0,0x6b};
  check(used==sizeof expected&&memcmp(raw,expected,sizeof expected)==0);
 }
 CanBridge_Service();check(CanBridge_SetWheelKi(20));CanBridge_Service();CanBridge_Service();
 check(CanBridge_Send(&speed));check(!CanBridge_SetWheelKi(10));
 CanBridge_Service();check(!CanBridge_SetWheelKi(10));
 for(unsigned preset=2;preset<=5;preset++){
 CanBridge_Init();check(CanBridge_Open());check(!CanBridge_SetWheelPidPreset(6));
 unsigned d_before=sent;check(CanBridge_SetWheelPidPreset((uint8_t)preset));CanBridge_Service();
 check(sent==d_before+12);
 for(unsigned a=0;a<4;a++){
  uint8_t raw[15];unsigned used=0;
  for(unsigned packet=0;packet<3;packet++){
   CanFrame_t *f=&sent_frames[d_before+a*3+packet];
   check(f->id==(((a+1)<<8)|packet));
   for(unsigned j=1;j<f->dlc;j++)raw[used++]=f->data[j];
  }
  uint8_t expected[]={0xc3,0,0,0,0x46,0x50,0,0,0,20,0,0x0b,0xb8,0,0x6b};
  if(preset==3){expected[11]=0x13;expected[12]=0x88;}
  if(preset==4){expected[4]=0x34;expected[5]=0xbc;expected[11]=0x0f;expected[12]=0xa0;}
  if(preset==5){expected[4]=0x57;expected[5]=0xe4;expected[11]=0x0f;expected[12]=0xa0;}
  check(used==sizeof expected&&memcmp(raw,expected,sizeof expected)==0);
 }
 }
 CanBridge_Init();check(!CanBridge_SaveWheelPidPreset5());check(CanBridge_Open());
 check(CanBridge_Send(&speed));check(!CanBridge_SaveWheelPidPreset5());CanBridge_Service();check(!CanBridge_SaveWheelPidPreset5());
 CanBridge_Init();check(CanBridge_Open());sent=0;check(CanBridge_SaveWheelPidPreset5());CanBridge_Service();check(sent==12);
 for(unsigned a=0;a<4;a++){
  uint8_t raw[15];unsigned used=0;
  for(unsigned packet=0;packet<3;packet++){
   CanFrame_t *f=&sent_frames[a*3+packet];check(f->id==(((a+1)<<8)|packet));
   for(unsigned j=1;j<f->dlc;j++)raw[used++]=f->data[j];
  }
  const uint8_t expected[]={0xc3,1,0,0,0x57,0xe4,0,0,0,20,0,0x0f,0xa0,0,0x6b};
  check(used==sizeof expected&&memcmp(raw,expected,sizeof expected)==0);
 }
 check(test_command_deadline()==0);
 check(test_ops_stop()==0);
 check(test_wire_timeout()==0);
 check(test_braking()==0);
 puts("nav CAN: passive observer, low-priority read requests and 500ms watchdog passed");return 0;
}

#endif /* TEST_OPS_PIPELINE */

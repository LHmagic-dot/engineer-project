/* Exercise the real bridge with HAL stubs. No hardware or serial ports. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define __MAIN_H
#define __CAN_H__
typedef struct {int unused;} CAN_HandleTypeDef;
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
uint32_t HAL_GetTick(void){return tick;}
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
int main(void){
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
 puts("nav CAN: passive observer, low-priority read requests and 500ms watchdog passed");return 0;
}

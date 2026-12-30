/* Compile the actual hardware adapter against an in-memory HAL, never a device. */
#define __MAIN_H
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef struct {uint32_t ESR,TSR;} CAN_TypeDef;
typedef struct {CAN_TypeDef *Instance;struct{uint32_t Prescaler,Mode,SyncJumpWidth,TimeSeg1,TimeSeg2,ReceiveFifoLocked,TransmitFifoPriority,AutoRetransmission;}Init;} CAN_HandleTypeDef;
typedef struct {uint32_t Pin,Mode,Speed,Alternate,Pull;} GPIO_InitTypeDef;
typedef struct {uint32_t StdId,ExtId,IDE,RTR,DLC;} CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
typedef struct {uint32_t FilterBank,SlaveStartFilterBank,FilterMode,FilterScale,FilterIdHigh,FilterIdLow,FilterMaskIdHigh,FilterMaskIdLow,FilterFIFOAssignment,FilterActivation;} CAN_FilterTypeDef;
typedef struct {uint32_t CR1,CCER,PSC,ARR,CCMR1,CCMR2,EGR,CCR1,CCR2,CCR3,CNT;} Timer;
static Timer timer;static struct{uint32_t CFGR;} rcc={1};static CAN_TypeDef can2;
#define TIM4 (&timer)
#define RCC (&rcc)
#define CAN2 (&can2)
#define GPIOB 2
#define GPIOD 4
#define GPIOE 5
#define GPIO_PIN_12 4096u
#define GPIO_PIN_13 8192u
#define GPIO_PIN_14 16384u
#define GPIO_MODE_AF_PP 2
#define GPIO_MODE_INPUT 0
#define GPIO_SPEED_FREQ_VERY_HIGH 3
#define GPIO_SPEED_FREQ_LOW 0
#define GPIO_AF9_CAN2 9
#define GPIO_AF2_TIM4 2
#define GPIO_PULLUP 1
#define GPIO_PULLDOWN 2
#define GPIO_PIN_RESET 0
#define CAN_TX_MAILBOX0 1u
#define CAN_TX_MAILBOX1 2u
#define CAN_TX_MAILBOX2 4u
#define CAN_ID_STD 0
#define CAN_ID_EXT 4u
#define CAN_RTR_DATA 0
#define CAN_MODE_NORMAL 0
#define CAN_SJW_1TQ 0
#define CAN_BS1_11TQ 0
#define CAN_BS2_2TQ 0
#define CAN_FILTERMODE_IDMASK 0
#define CAN_FILTERSCALE_32BIT 0
#define CAN_FILTER_FIFO0 0
#define CAN_RX_FIFO0 0
#define CAN_ESR_BOFF 4u
#define CAN_ESR_EPVF 2u
#define CAN_FLAG_FOV0 1u
#define CAN_TSR_RQCP0 1u
#define CAN_TSR_TXOK0 2u
#define CAN_TSR_ABRQ0 128u
#define RCC_CFGR_PPRE1 1u
#define TIM_EGR_UG 1u
#define TIM_CR1_ARPE 128u
#define TIM_CR1_CEN 1u
#define HAL_OK 0
#define ENABLE 1
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
#define __HAL_RCC_CAN1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_CAN2_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM4_CLK_ENABLE() ((void)0)
static bool rx_overrun;
#define __HAL_CAN_GET_FLAG(h,f) (rx_overrun)
#define __HAL_CAN_CLEAR_FLAG(h,f) (rx_overrun=false)
#ifdef TEST_DEPLOYED_CONFIG
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"
#else
#define BOARD_CAN2_X_DM_SETUP_H
#define RC_MANUAL_COMMISSIONING_AXES_MASK 0u
#define RC_YAW_24V_WIRING_AND_ENVELOPE_VERIFIED 1
#define RC_YAW_24V_VARIANT_CONFIRMED 0 /* Unknown variant keeps conservative supply floor. */
#define RC_CAN2_PB13_PB12_CONFIRMED 1
#ifndef RC_CAN2_COMMON_BITRATE
#define RC_CAN2_COMMON_BITRATE 1000000u
#endif
#define RC_YAW_CAN_ID 1
#define RC_YAW_MASTER_ID 0
#define RC_LIFT_X_CAN_CONFIRMED 1
#define RC_EXTEND_X_CAN_CONFIRMED 1
#define RC_LIFT_LIMITS_DIRECTION_AND_LOAD_VERIFIED 1
#define RC_EXTEND_LIMITS_DIRECTION_AND_LOAD_VERIFIED 1
#define RC_LIFT_CAN_ID 5
#define RC_EXTEND_CAN_ID 6
#define RC_LIFT_DIRECTION 1
#define RC_EXTEND_DIRECTION -1
#define RC_AXIS_SPEED_LIMIT_RPM10 100
#define RC_AXIS_ACCEL_RPM_S 50
#define RC_SERVO_PD12_PD13_PD14_VERIFIED 1
#define RC_SERVO_SIGNAL_LOSS_STOPS_VERIFIED 1
#define RC_GRIPPER_SERVO_KIND 1
#define RC_TRIM_SERVO_KIND 1
#define RC_CAROUSEL_SERVO_KIND 1
#define RC_GRIPPER_NEUTRAL_US 1500
#define RC_TRIM_NEUTRAL_US 1500
#define RC_CAROUSEL_NEUTRAL_US 1500
#define RC_SERVO_SPAN_US 100
#define RC_LIMIT_GPIO GPIOE
#define RC_YAW_NEG_PIN 1u
#define RC_YAW_POS_PIN 2u
#define RC_LIFT_NEG_PIN 4u
#define RC_LIFT_POS_PIN 8u
#define RC_EXTEND_NEG_PIN 16u
#define RC_EXTEND_POS_PIN 32u
#define RC_GRIPPER_NEG_PIN 64u
#define RC_GRIPPER_POS_PIN 128u
#define RC_TRIM_NEG_PIN 256u
#define RC_TRIM_POS_PIN 512u
#define RC_CAROUSEL_NEG_PIN 1024u
#define RC_CAROUSEL_POS_PIN 2048u
#endif
static uint32_t now=1000;static uint16_t inputs;static unsigned pwm_pins_enabled,sends,can1_sends;
#ifdef TEST_DEPLOYED_CONFIG
static bool shipping_feedback;
#endif
static bool reject_stop,fail_init;static unsigned used_mailboxes;static unsigned init_count;
static uint32_t abort_mask;static CAN_FilterTypeDef filters[3];static unsigned filter_count;
#include "can_bridge.h"
static CanFrame_t last_frame;
static CanFrame_t rx_queue[32];static unsigned rx_head,rx_tail;
static CanFrame_t sent_frames[4096];
static void write_register(uint32_t *reg,uint32_t value){
 assert(reg==&can2.TSR);unsigned mask=0;
 for(unsigned i=0;i<3;i++){
  if(value&(CAN_TSR_RQCP0<<(8*i)))*reg&=~(0x0fu<<(8*i));
  if(value&(CAN_TSR_ABRQ0<<(8*i))){mask|=1u<<i;used_mailboxes&=~(1u<<i);*reg|=CAN_TSR_RQCP0<<(8*i);}
 }
 if(mask)abort_mask=mask;
}
#define WRITE_REG(REG,VAL) write_register(&(REG),(VAL))
uint32_t HAL_GetTick(void){return now;}
uint32_t HAL_RCC_GetPCLK1Freq(void){return 42000000;}
void HAL_GPIO_Init(unsigned port,GPIO_InitTypeDef *g){if(port==GPIOD&&g->Mode==GPIO_MODE_AF_PP)pwm_pins_enabled|=g->Pin;}
int HAL_GPIO_ReadPin(unsigned port,uint16_t pin){(void)port;return (inputs&pin)!=0;}
int HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h,uint32_t m){assert(h->Instance==CAN2);abort_mask=m;used_mailboxes&=~m;return 0;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h){assert(h->Instance==CAN2);return 3u-((used_mailboxes&1u)!=0)-((used_mailboxes&2u)!=0)-((used_mailboxes&4u)!=0);}
int HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *t,const uint8_t *d,uint32_t *box){
 assert(h->Instance==CAN2);if(reject_stop&&t->IDE==CAN_ID_EXT&&d[0]==0xfe)return 1;
 for(unsigned i=0;i<3;i++)if(!(used_mailboxes&(1u<<i))){
  used_mailboxes|=1u<<i;*box=1u<<i;last_frame=(CanFrame_t){.id=t->IDE==CAN_ID_EXT?t->ExtId:t->StdId,.ext=t->IDE==CAN_ID_EXT,.rtr=t->RTR!=CAN_RTR_DATA,.dlc=(uint8_t)t->DLC};
  memcpy(last_frame.data,d,t->DLC);assert(sends<4096);sent_frames[sends++]=last_frame;return 0;
 }return 1;
}
int HAL_CAN_Init(CAN_HandleTypeDef *h){assert(h->Instance==CAN2);assert(h->Init.Prescaler==(RC_CAN2_COMMON_BITRATE==500000u?6u:3u));assert(h->Init.AutoRetransmission==ENABLE);init_count++;return fail_init?1:0;}
int HAL_CAN_Start(CAN_HandleTypeDef *h){(void)h;return 0;}
int HAL_CAN_Stop(CAN_HandleTypeDef *h){(void)h;return 0;}
int HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,CAN_FilterTypeDef *f){assert(h->Instance==CAN2);assert(f->FilterBank>=14&&f->SlaveStartFilterBank==14);filters[filter_count++%3]=*f;return 0;}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h,uint32_t f){assert(h->Instance==CAN2);(void)f;return rx_head-rx_tail;}
int HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t f,CAN_RxHeaderTypeDef *hdr,uint8_t *data){
 assert(h->Instance==CAN2);(void)f;if(rx_tail==rx_head)return 1;CanFrame_t r=rx_queue[rx_tail++%32];
 *hdr=(CAN_RxHeaderTypeDef){.StdId=r.id,.ExtId=r.id,.IDE=r.ext?CAN_ID_EXT:CAN_ID_STD,.RTR=r.rtr?1:CAN_RTR_DATA,.DLC=r.dlc};memcpy(data,r.data,8);return 0;
}
#ifndef TEST_CAN1_REPLAY
static bool bridge_is_open=true;
bool CanBridge_IsOpen(void){return bridge_is_open;}
static uint8_t recent_wheels,wheel_timeout,braking_wheels;
uint8_t CanBridge_BrakingWheelMask(uint32_t t){(void)t;return braking_wheels;}
void CanBridge_ObserveWheelSpeed(unsigned a,uint16_t rpm,bool reverse,uint32_t t){(void)a;(void)rpm;(void)reverse;(void)t;}
uint8_t CanBridge_WheelTimeoutMask(void){return wheel_timeout;}
uint8_t CanBridge_RecentWheelMask(uint32_t t){(void)t;return recent_wheels;}
bool CanBridge_Send(const CanFrame_t *f){(void)f;can1_sends++;return true;}
bool CanBridge_PriorityStop(uint8_t a){(void)a;can1_sends++;return true;}
#endif
#include "../Core/Src/mechanism_port.c"
static void enqueue(CanFrame_t f){rx_queue[rx_head++%32]=f;}
static void finish_all_tx(void){
 for(unsigned i=0;i<3;i++)if(used_mailboxes&(1u<<i))can2.TSR|=(CAN_TSR_RQCP0|CAN_TSR_TXOK0)<<(8*i);
 collect_tx_completions();can2.TSR=0;used_mailboxes=0;
}
static void poll_once(uint32_t t){
 now=t;can2.TSR=0;
 for(unsigned i=0;i<3;i++)if(used_mailboxes&(1u<<i))can2.TSR|=3u<<(8*i);
 used_mailboxes=0;
#ifdef TEST_DEPLOYED_CONFIG
 if(shipping_feedback)for(unsigned i=0;i<2;i++){
  if(status_waiting[i])enqueue((CanFrame_t){.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=4,.data={0x3c,3,1,0x6b}});
  if(speed_waiting[i])enqueue((CanFrame_t){.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=5,.data={0x35,0,0,0,0x6b}});
  if(pos_waiting[i])enqueue((CanFrame_t){.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=7,.data={0x36,0,0,0,0,0,0x6b}});
 }
#endif
 MP_Service(now);can2.TSR=0;
}
static void poll_at(uint32_t t){while((uint32_t)(t-now)>10u)poll_once(now+10u);poll_once(t);}
static void status_reply(unsigned id){enqueue((CanFrame_t){.ext=1,.id=id<<8,.dlc=4,.data={0x3c,3,1,0x6b}});}
static void stopped_reply(unsigned id){enqueue((CanFrame_t){.ext=1,.id=id<<8,.dlc=5,.data={0x35,0,0,0,0x6b}});}
static void refresh_status(unsigned i){
 for(unsigned k=0;k<20&&(!status_waiting[i]||(uint32_t)(now-status_request[i])>=90u);k++)poll_at(now+10u);
 assert(status_waiting[i]&&(uint32_t)(now-status_request[i])<90u);status_reply(step_id[i]);poll_at(now+1u);
}
static void confirm_stopped(unsigned i){
 for(unsigned k=0;k<50&&(step_stopping&(1u<<i));k++){
  unsigned before=sends;
  poll_at(now+10u);
  for(unsigned n=before;n<sends;n++)assert(!(sent_frames[n].ext&&sent_frames[n].data[0]==0xf3));
  if(speed_waiting[i]){stopped_reply(step_id[i]);poll_at(now+1u);}
  if(step_stopping&(1u<<i))for(unsigned n=before;n<sends;n++)assert(!(sent_frames[n].ext&&sent_frames[n].data[0]==0xf3));
 }
 assert(!(step_stopping&(1u<<i)));
}
static void prepare_axis(unsigned i){
 refresh_status(i);assert(MP_EnableAxis(i+1u,now));
 confirm_stopped(i);poll_at(now+10u);refresh_status(i);poll_at(now+1u);
 assert(!MP_Busy()&&(MP_ReadyMask(now)&(1u<<(i+1u))));
}
#ifdef TEST_DEPLOYED_CONFIG
static void host_extension_config(uint8_t mode,uint16_t current,uint8_t flags){
 finish_all_tx();wheel_seen=15;
 for(unsigned i=0;i<4;i++){wheel_at[i]=now;wheel_rpm[i]=0;}
 assert(MP_QueryConfig(2,now));finish_all_tx();
 uint8_t cfg[35]={0x25,0x18,0,0,1,3,2,0,16,1,0,0,2,0x58,0x0b,0xb8,0x0b,0xb8,5,0x78,5,9,0,1,0,1,0,8,8,0x98,7,0xd0,0,8,0x6b};
 cfg[3]=mode;cfg[12]=(uint8_t)(current>>8);cfg[13]=(uint8_t)current;
 for(unsigned packet=0;packet<5;packet++){
  CanFrame_t f={.id=0x600|packet,.ext=1,.dlc=8,.data={0x42}};
  memcpy(f.data+1,cfg+7*packet,7);pid_receive(&f,now);
 }
 assert(MP_QueryMotorInfo(2,0x1a,now));finish_all_tx();
 CanFrame_t options={.id=0x600,.ext=1,.dlc=4,.data={0x1a,0,0,0x6b}};
 options.data[2]=flags;pid_receive(&options,now);
 diag_speed_valid|=2;diag_pos_valid|=2;diag_speed_rpm10[1]=0;
 diag_pos_at[1]=diag_speed_at[1]=now;
}
static void host_extension_proof(void){host_extension_config(0,600,0);}
#endif
#ifdef TEST_DEPLOYED_CONFIG
static void test_normal_yaw_release(void){
 /* UI release -> MR/PV zero -> MP_StopAll; repeated stop must not turn
  * a pre-enable cancellation into an emergency fault. */
 for(unsigned path=0;path<2;path++)for(unsigned phase=DM_PRECHECK;phase<=DM_WAIT_ENABLED;phase++)for(unsigned step=0;step<=8;step+=8){
  finish_all_tx();yaw.state=(DM_State)phase;yaw.manual=true;yaw.manual_cancel=false;
  yaw.step=(uint8_t)step;yaw.fault=DM_OK;MP_SetParallelMonitor(path!=0);
  assert(MP_Output(0,MR_YAW,0));MP_SetParallelMonitor(false);MP_StopAll();MP_StopAll();
  assert(yaw.fault==DM_OK&&yaw.manual_cancel);
  assert(yaw.state>=DM_PRECHECK&&yaw.state<=DM_WAIT_OFF);
 }
 MP_SetParallelMonitor(false);finish_all_tx();
 DM_Config config=yaw.config;DM_Init(&yaw,config,yaw_send,0);
}
#endif
static void test_yaw_trace(void){
 /* Pure in-memory sessions, using the shipping RX dispatcher and DM controller. */
 finish_all_tx();sends=0;inputs=0;port_fault=can2_fault=false;can2.ESR=0;
 calibration_active=mode_waiting=mode_unverified=pid_unverified=pid_waiting=pid_write_waiting=false;
 step_moving=step_stopping=step_enabling=servo_started=servo_stopping=0;
 have_service=false;rx_head=rx_tail=0;MP_Init();
 MP_YawTraceInfo info;MP_YawTraceEntry entry,copy;
 assert(MP_GetYawTraceInfo(&info)&&info.count==0&&info.session==0);
 assert(!MP_GetYawTraceEntry(0,&entry));
 for(unsigned session=0;session<3;session++){
  if(session==2){now=UINT32_MAX-15u;have_service=false;}
  yaw.state=DM_DONE;yaw_probe_seen=true;yaw_probe_at=now;
  assert(MP_Output(0,MR_YAW,1000));assert(yaw.state==DM_PRECHECK);
  assert(!MP_GetYawTraceInfo(&info)&&!MP_GetYawTraceEntry(0,&entry));
  /* Complete preflight in memory; this test exercises logging, not parameter IO. */
  yaw.state=DM_RUNNING;yaw.limits=(DM_Limits){12.5f,10,10};
  yaw.mode=2;yaw.mode_verified=true;yaw.mode_uncertain=false;yaw.gear_ratio=10;
  yaw.native_accel=.004f;yaw.native_decel=-.004f;yaw.native_max_speed=1.2f;
  yaw.have_feedback=true;yaw.feedback.status=1;yaw.feedback.velocity=0;
  yaw.last_rx=yaw.last_poll=yaw.target_at=now;yaw.run_at=now;yaw.target_position=0;
  yaw.have_position=false;
  if(session==2)yaw.manual_velocity=0; /* Native overspeed must still fault. */
  unsigned count=session==0?320:session==1?340:2;
  uint32_t first=now+10;
  for(unsigned i=0;i<count;i++){
   finish_all_tx();now+=10;yaw.manual_ms=now;yaw.target_position=0;
   /* A native position/velocity submission must be attached to the next RX sample. */
   DM_Frame mit;assert(DM_PackPositionVelocity(1,.0001f*i,.1f,&mit));
   assert(yaw_send(0,&mit));
   unsigned vi=session==1&&i==70?2076:session==2&&i==0?2080:2048;
   CanFrame_t fb={.id=RC_YAW_MASTER_ID,.dlc=8,.data={0x11,0x80,0,0,0x08,0,30,30}};
   fb.data[3]=(uint8_t)(vi>>4);fb.data[4]=(uint8_t)((vi<<4)|8);
   if(i==0){
    /* Neither parameter writes to 7FF nor special enable/disable packets are movement targets. */
    DM_Frame special={.id=1,.len=8,.data={255,255,255,255,255,255,255,0xfd}};
    finish_all_tx();assert(yaw_send(0,&special));
    DM_Frame parameter={.id=0x7ff,.len=8,.data={1,0,0x55,3,0,0,0,0}};
    assert(yaw_send(0,&parameter));
    /* Parameter replies must not count as shaft samples. */
    enqueue((CanFrame_t){.id=RC_YAW_MASTER_ID,.dlc=8,.data={1,0,0x33,0x0a,1,0,0,0}});
   }
   enqueue(fb);MP_Service(now);
   if(session==2)assert(yaw.state==DM_FAULT&&yaw.fault==DM_TOO_FAST);
  }
  yaw.state=session==2?DM_FAULT:DM_DONE;finish_all_tx();MP_Service(now+1);now++;
  assert(MP_GetYawTraceInfo(&info)&&info.session==session+1&&info.frozen);
  assert(info.count==(session==2?1:MP_YAW_TRACE_CAPACITY));
  assert(info.total==(session==2?1:count));
  assert(info.reason==(session==2?MP_YAW_TRACE_FAULT:MP_YAW_TRACE_DONE));
  assert(info.triggered==(session==2));
  assert(info.peak_velocity_urad_s>=(session==2?150000:session==1?130000:0));
  if(session==2)assert(info.trigger_index==0&&info.post_left==20&&info.trigger_at==first);
  assert(MP_GetYawTraceEntry(0,&entry)&&entry.at==first+(session==0?640:session==1?840:0));
  assert(entry.tx_valid&&entry.tx_at==entry.at);
  assert(entry.velocity_urad_s>(session==2?150000:2000)&&entry.velocity_urad_s<(session==2?160000:3000));
  DM_Frame expected;assert(DM_PackPositionVelocity(1,.0001f*(session==0?64:session==1?84:0),.1f,&expected));
  assert(entry.tx_id==0x101&&!memcmp(entry.tx,expected.data,8));
  assert(entry.status==1&&entry.position_urad>0&&entry.position_urad<300);
  copy=entry;assert(MP_GetYawTraceEntry(0,&entry)&&!memcmp(&entry,&copy,sizeof entry));
  MP_YawTraceInfo saved=info;assert(!MP_GetYawTraceEntry(info.count,&entry));
  enqueue((CanFrame_t){.id=RC_YAW_MASTER_ID,.dlc=8,.data={1,0x80,0,0x80,8,0,30,30}});
  finish_all_tx();MP_Service(now+1);now++;
  assert(MP_GetYawTraceInfo(&info)&&!memcmp(&info,&saved,sizeof info));
  if(session==2){yaw.state_at=now-300u;yaw.now=now;yaw.feedback.status=0;}
  assert(MP_Reset());assert(MP_GetYawTraceInfo(&info)&&info.session==saved.session&&info.total==saved.total);
  assert(MP_Output(0,MR_YAW,0));assert(MP_GetYawTraceInfo(&info)&&info.session==saved.session&&info.total==saved.total);
  inputs=RC_YAW_POS_PIN;assert(!MP_Output(0,MR_YAW,1000));inputs=0;
  assert(MP_GetYawTraceInfo(&info)&&info.session==saved.session&&info.total==saved.total);
 }
 puts("PASS yaw trace: oldest-first 256 ring, immediate overspeed fault freeze, stop freeze, new-session reset, immutable stopped reads");
}
int main(void){
 MP_Init();assert(sends==0&&can1_sends==0&&pwm_pins_enabled==0&&TIM4->CCER==0);
#ifdef TEST_DEPLOYED_CONFIG
 assert(RC_CAN2_COMMON_BITRATE==1000000u);
 assert(init_count==1&&filter_count==3);
 assert(MP_ReadyMask(now)==0); /* Inert until actual feedback arrives. */
 uint8_t neg,pos;MP_Limits(&neg,&pos);assert((neg&7u)==0&&(pos&7u)==0);
 poll_at(1000);
 /* Enabled feedback after boot cannot substitute for operator preparation. */
 status_reply(5);poll_at(1010);assert(!(MP_ReadyMask(now)&2));
 assert(step_diag[0].rx==1 && step_diag[1].rx==0);
 assert(step_wire[0][0].count==1 && step_wire[0][0].dlc==4 &&
        step_wire[0][0].data[0]==0x3c && step_wire[0][0].data[3]==0x6b);
 assert(!step_wire[1][0].count);
 assert(step_diag[0].tx_ok>=step_diag[0].valid && step_diag[1].valid==0);
 assert(!MP_Output(0,MR_LIFT,250));
 for(unsigned k=0;k<20&&(!status_waiting[0]||(uint32_t)(now-status_request[0])>=90u);k++)poll_at(now+10u);
 enqueue((CanFrame_t){.ext=1,.id=0x500,.dlc=4,.data={0x3c,3,0,0x6b}});poll_at(now+1u);
 assert(!(MP_ReadyMask(now)&2));assert(MP_EnableAxis(MR_LIFT,now));
 assert(MP_Busy()&&last_frame.data[0]==0xfe);
 confirm_stopped(0);poll_at(now+10u);
 bool enabled_sent=false;for(unsigned i=0;i<sends;i++)if(sent_frames[i].id==0x500&&sent_frames[i].dlc==5&&sent_frames[i].data[0]==0xf3){
  const uint8_t enable[]={0xf3,0xab,1,0,0x6b};assert(memcmp(sent_frames[i].data,enable,5)==0);enabled_sent=true;
 }
 assert(enabled_sent);refresh_status(0);poll_at(now+1u);assert(!MP_Busy());
 assert(MP_ReadyMask(now)&2);
 /* Explicit preparation did not send any speed command. */
 for(unsigned i=0;i<sends;i++)assert(sent_frames[i].data[0]!=0xf6);
 /* Cancel a second preparation before stop confirmation: no late enable. */
 for(unsigned i=0;i<20&&(!status_waiting[0]||(uint32_t)(now-status_request[0])>=90u);i++)poll_at(now+10u);
 enqueue((CanFrame_t){.ext=1,.id=0x500,.dlc=4,.data={0x3c,3,0,0x6b}});poll_at(now+1u);
 assert(MP_EnableAxis(MR_LIFT,now));unsigned before_cancel=sends;MP_StopAll();confirm_stopped(0);poll_at(now+100u);
 for(unsigned i=before_cancel;i<sends;i++)assert(sent_frames[i].data[0]!=0xf3);
 /* An already-enabled drive still needs a stop + fresh zero-speed confirmation. */
 refresh_status(1);assert(!MP_EnableAxis(MR_EXTEND,now));
 host_extension_config(1,600,0);refresh_status(1);assert(!MP_EnableAxis(MR_EXTEND,now));
 host_extension_config(0,601,0);refresh_status(1);assert(!MP_EnableAxis(MR_EXTEND,now));
 host_extension_config(0,600,2);refresh_status(1);assert(!MP_EnableAxis(MR_EXTEND,now));
 host_extension_proof();refresh_status(1);
 diag_pos_at[1]=now-300u;assert(!MP_EnableAxis(MR_EXTEND,now));
 diag_pos_at[1]=now;diag_speed_at[1]=now-300u;assert(!MP_EnableAxis(MR_EXTEND,now));
 host_extension_proof();assert(MP_Reset());refresh_status(1);
 assert(!MP_EnableAxis(MR_EXTEND,now)); /* Reboot/reset proof must be rebuilt. */
 host_extension_proof();refresh_status(1);
 poll_at(now+310u);refresh_status(1);
 diag_pos_at[1]=diag_speed_at[1]=now;diag_speed_valid|=2;diag_pos_valid|=2;
 assert(!MP_EnableAxis(MR_EXTEND,now)); /* Feedback loss invalidates mode/X proofs. */
 host_extension_proof();refresh_status(1);
 /* A recovery frame at exactly 300ms must not hide the preceding feedback gap. */
 diag_pos_at[1]=diag_speed_at[1]=step_at[1]=now-300u;have_service=true;last_service=now-10u;
 pos_waiting[1]=pos_sent[1]=speed_waiting[1]=speed_sent[1]=status_waiting[1]=status_sent[1]=true;
 pos_request[1]=speed_request[1]=status_request[1]=now-20u;
 enqueue((CanFrame_t){.id=0x600,.ext=1,.dlc=7,.data={0x36,0,0,0,0,0,0x6b}});
 stopped_reply(6);status_reply(6);poll_at(now);
 assert(!MP_EnableAxis(MR_EXTEND,now));
 host_extension_proof();refresh_status(1);
 /* A gap must also clear X proof while a new config query has open proof pending. */
 assert(MP_QueryConfig(2,now));assert(!extend_open_verified&&extend_x_verified);
 diag_pos_at[1]=diag_speed_at[1]=step_at[1]=now-300u;have_service=true;last_service=now-10u;
 poll_at(now);assert(!extend_x_verified);
 assert(MP_Reset());host_extension_proof();refresh_status(1);
 shipping_feedback=true;
 for(unsigned axis=0;axis<2;axis++){
  if(axis==1)host_extension_proof();
  refresh_status(axis);unsigned begin=sends;
  assert(MP_EnableAxis(axis+1u,now));
  assert(MP_Busy()&&sends>begin&&last_frame.data[0]==0xfe);
  confirm_stopped(axis);poll_at(now+10u);refresh_status(axis);poll_at(now+1u);
  assert(!MP_Busy());bool found=false;
  for(unsigned n=begin;n<sends;n++){
   assert(sent_frames[n].data[0]!=0xf6);
   if(sent_frames[n].ext&&sent_frames[n].id==(uint32_t)step_id[axis]<<8&&sent_frames[n].data[0]==0xf3)found=true;
  }
  assert(found);
 }
 refresh_status(0);
 refresh_status(1);
 diag_pos_at[1]=diag_speed_at[1]=now;
 for(unsigned i=0;i<30&&!(MP_ReadyMask(now)&1u);i++){
  poll_at(now+10u);if(yaw_probe_waiting)enqueue((CanFrame_t){.id=0,.dlc=8,.data={1,0,0x33,0x0a,1,0,0,0}});
 }
 assert((MP_ReadyMask(now)&7u)==7u);assert((MP_ReadyMask(now)&0x38u)==0);
 {
  uint32_t since=now-110;
  for(unsigned i=0;i<4;i++){wheel_at[i]=now;wheel_rpm[i]=0;}
  wheel_seen=15;
  for(unsigned round=0;round<2;round++)for(unsigned i=0;i<2;i++){
   uint32_t sample=now-60+60*round;
   CanFrame_t f={.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=7,.data={0x36,0,0,0,0,13,0x6b}};
   pos_waiting[i]=pos_sent[i]=true;pos_request[i]=sample;step_receive(&f,sample);
   f=(CanFrame_t){.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=5,.data={0x35,0,0,0,0x6b}};
   speed_waiting[i]=speed_sent[i]=true;speed_request[i]=sample;step_receive(&f,sample);
   step_at[i]=now;
  }
  assert(MP_CanKeepPreparation(now,since));
  assert(!MP_CanKeepPreparation(now,now-50));
  diag_speed_rpm10[0]=1;assert(!MP_CanKeepPreparation(now,since));diag_speed_rpm10[0]=0;
  step_stopping=2;assert(!MP_CanKeepPreparation(now,since));step_stopping=0;
  port_fault=true;assert(!MP_CanKeepPreparation(now,since));port_fault=false;
  can2.ESR=CAN_ESR_BOFF;assert(!MP_CanKeepPreparation(now,since));can2.ESR=0;
  wheel_rpm[3]=1;assert(!MP_CanKeepPreparation(now,since));wheel_rpm[3]=0;
  assert(!MP_CanKeepPreparation(now+300u,since));
  assert(MP_CanKeepPreparation(now,since));
 }
 assert(MP_Output(0,MR_LIFT,250));assert(last_frame.ext&&last_frame.id==0x500&&last_frame.data[5]==25);
 /* A refused reset is not permission to discard running preparation. */
 assert(!MP_Reset()&&step_prepared==3&&extend_open_verified&&extend_x_verified);
 assert(MP_Output(0,MR_LIFT,0));assert(!MP_Reset()&&step_prepared==3);confirm_stopped(0);
 refresh_status(1);diag_pos_at[1]=diag_speed_at[1]=now;assert(MP_Output(0,MR_EXTEND,-250));assert(last_frame.ext&&last_frame.id==0x600&&last_frame.data[1]==1&&last_frame.data[5]==25);
 assert(step_reference_active&2u); /* Single-axis commands also use host tracking. */
 /* A native velocity spike without measured displacement is not sustained overspeed. */
 speed_waiting[1]=speed_sent[1]=true;speed_request[1]=now;
 CanFrame_t velocity_spike={.id=0x600,.ext=1,.dlc=5,.data={0x35,1,0,96,0x6b}};
 step_receive(&velocity_spike,now);assert(!MP_Fault());
 assert(MP_Output(0,MR_EXTEND,0));confirm_stopped(1);
 for(unsigned i=0;i<30&&!(MP_ReadyMask(now)&1u);i++){
  poll_at(now+10u);
  if(yaw_probe_waiting)enqueue((CanFrame_t){.id=0,.dlc=8,.data={1,0,0x33,0x0a,1,0,0,0}});
 }
 assert(MP_Output(0,MR_YAW,250));assert(yaw.state==DM_PRECHECK);
 unsigned precheck_start=sends;poll_at(now+10u);bool precheck_sent=false;
 for(unsigned j=precheck_start;j<sends;j++){
  precheck_sent|=sent_frames[j].id==0x7ff&&!sent_frames[j].ext&&sent_frames[j].data[2]==0x33;
  assert(sent_frames[j].ext||sent_frames[j].id==0x7ff); /* no MIT motion before precheck */
 }
 assert(precheck_sent);
 assert(MP_Output(0,MR_YAW,0));assert(yaw.fault==DM_OK&&yaw.manual_cancel);
 test_normal_yaw_release();
 assert(!MP_Output(0,MR_GRIPPER,250));assert(pwm_pins_enabled==0);
 /* Real scheduler cadence must populate the 250ms position observer window. */
 XO_Reset(&extend_observer);
 for(unsigned cycle=0;cycle<60;cycle++){
  poll_at(now+10u);
  if(pos_waiting[1]&&pos_sent[1]){
   enqueue((CanFrame_t){.id=0x600,.ext=1,.dlc=7,.data={0x36,0,0,0,0,0,0x6b}});
   poll_at(now+1u);
  }
 }
 MP_Diagnostics observed;MP_GetDiagnostics(&observed,now);
 assert(observed.extension_speed_observed_valid&&observed.extension_speed_observed_rpm10==0);
 /* Immediate native hard ceiling remains independent of window warm-up. */
 finish_all_tx();step_moving=2;step_stopping=0;step_command_rpm10[1]=15;
 speed_waiting[1]=speed_sent[1]=true;speed_request[1]=now;
 CanFrame_t hard_fast={.id=0x600,.ext=1,.dlc=5,.data={0x35,0,0,101,0x6b}};
 step_receive(&hard_fast,now);assert(port_fault&&fault_reason==1&&fault_speed==101&&(step_stopping&2));
 /* A position-confirmed sustained overspeed also stops, even without a speed reply. */
 finish_all_tx();port_fault=false;step_stopping=0;step_moving=2;fault_reason=0;
 XO_Reset(&extend_observer);XO_Update(&extend_observer,0,false,now-300u);
 XO_Update(&extend_observer,90,false,now-50u);
 pos_waiting[1]=pos_sent[1]=true;pos_request[1]=now;
 CanFrame_t displaced={.id=0x600,.ext=1,.dlc=7,.data={0x36,0,0,0,0,120,0x6b}};
 step_receive(&displaced,now);assert(port_fault&&fault_reason==1&&fault_speed>55&&(step_stopping&2));
 puts("PASS shipped configuration: 1M CAN2, all three axes reachable by manual command, servo disabled, boot inert");return 0;
#endif
 if(RC_CAN2_COMMON_BITRATE==0u){
  poll_at(1000);assert(init_count==0&&sends==0&&!(MP_ReadyMask(now)&7));
  assert(!MP_Output(0,MR_LIFT,250));puts("PASS unknown CAN2 bitrate: no init/TX/motion");return 0;
 }
 assert(init_count==1&&filter_count==3);assert(filters[0].FilterMaskIdLow==6);
 assert(filters[1].FilterIdLow==0x2804u&&filters[2].FilterIdLow==0x3004u);
 assert(filters[1].FilterMaskIdHigh==0xffff&&filters[1].FilterMaskIdLow==0xf806);
 assert(MP_ReadyMask(now)==0x38);
 CanFrame_t status={.ext=1,.id=0x500,.dlc=4,.data={0x3c,3,1,0x6b}};MP_OnCan(&status,now);
 assert(!(MP_ReadyMask(now)&2)); /* CAN1 replies must never arm CAN2 axes. */
 enqueue(status);poll_at(1000);assert(!(MP_ReadyMask(now)&2)); /* unsolicited */
 status_reply(5);poll_at(1010);assert(!(MP_ReadyMask(now)&2));
 poll_at(1025);status_reply(6);poll_at(1030);assert(!(MP_ReadyMask(now)&6));
 prepare_axis(0);prepare_axis(1);refresh_status(0);
 for(unsigned i=0;i<30&&!(MP_ReadyMask(now)&1u);i++){
  poll_at(now+10u);if(yaw_probe_waiting)enqueue((CanFrame_t){.id=0,.dlc=8,.data={1,0,0x33,0x0a,1,0,0,0}});
 }
 assert((MP_ReadyMask(now)&7u)==7u);
 assert(MP_Output(0,MR_LIFT,250));
 const uint8_t expected[8]={0xf6,0,0,50,0,25,0,0x6b};
 assert(last_frame.ext&&last_frame.id==0x500&&last_frame.dlc==8&&memcmp(last_frame.data,expected,8)==0);
 /* Standard parameter traffic and extended traffic retain separate mailbox ownership. */
 DM_Frame read={.id=0x7ff,.len=4,.data={1,0,0x33,0x0a}};assert(yaw_send(0,&read));
 assert(MP_Output(0,MR_LIFT,0));assert(MP_Busy());
 assert(abort_mask==1u);assert(last_frame.ext&&last_frame.id==0x500&&last_frame.data[0]==0xfe);
 assert(MP_ReadyMask(now)&(1u<<MR_EXTEND)); /* lift stopping cannot mask extension */
 assert(!(MP_StoppedMask(now)&(1u<<MR_LIFT)));
 uint32_t stopped_at=now;
 poll_at(stopped_at+50);stopped_reply(5);poll_at(stopped_at+60);assert(MP_Busy());
 poll_at(stopped_at+100);stopped_reply(5);poll_at(stopped_at+110);assert(MP_Busy());
 poll_at(stopped_at+150);stopped_reply(5);poll_at(stopped_at+160);if(MP_Busy())confirm_stopped(0);assert(!MP_Busy());
 TIM4->CNT=12000;assert(MP_Output(0,MR_GRIPPER,250));assert(TIM4->CCR1==1525&&(TIM4->CCER&1)&&TIM4->CNT==0);
 assert(MP_Output(0,MR_GRIPPER,0));assert(TIM4->CCR1==1500&&MP_Busy());
 uint32_t servo_stopped_at=now;
 poll_at(servo_stopped_at+99);assert(TIM4->CCER&1);poll_at(servo_stopped_at+100);assert(!(TIM4->CCER&1)&&!MP_Busy());
 inputs=RC_GRIPPER_POS_PIN;assert(!MP_Output(0,MR_GRIPPER,250));inputs=0;
 /* A CAN2 wheel frame cannot populate CAN1 chassis telemetry. */
 enqueue((CanFrame_t){.ext=1,.id=0x100,.dlc=5,.data={0x35,0,0,0,0x6b}});poll_at(now+1u);assert(wheel_seen==0);
 /* Wrong IDE/packet/checksum/sign cannot become a good ZDT reply. */
 refresh_status(1);uint32_t before=step_at[1];
 assert(step_diag[1].rx && step_diag[1].valid && step_diag[1].tx_ok);
 uint32_t valid_before=step_diag[1].valid;
 CanFrame_t invalid={.id=0x600,.dlc=4,.data={0x3c,3,1,0x6b}};
 enqueue(invalid);invalid.ext=1;invalid.id=0x601;enqueue(invalid);invalid.id=0x600;invalid.data[3]=0;enqueue(invalid);
 poll_at(now+1u);assert(step_at[1]==before && step_diag[1].valid==valid_before);
 assert(MP_Output(0,MR_EXTEND,250));assert(last_frame.ext&&last_frame.id==0x600&&last_frame.dlc==8&&last_frame.data[1]==1&&last_frame.data[5]==25);
 /* Failed stop submission is retained, retries target CAN2 ID6 only. */
 reject_stop=true;assert(!MP_Output(0,MR_EXTEND,0));assert(MP_Busy());poll_at(now+100u);assert(MP_Busy());
 reject_stop=false;confirm_stopped(1);
 /* Negative command ACK latches a port fault and begins controlled stop. */
 refresh_status(0);assert(MP_Output(0,MR_LIFT,250));
 enqueue((CanFrame_t){.ext=1,.id=0x500,.dlc=3,.data={0xf6,0xe2,0x6b}});poll_at(now+1u);
 assert(MP_Fault()&&MP_Busy());confirm_stopped(0);assert(MP_Reset());
 refresh_status(0);assert(!(MP_ReadyMask(now)&2));assert(!MP_Output(0,MR_LIFT,250));prepare_axis(0);
 /* Pending transfer failure faults the shared bus, not just the DM controller. */
 refresh_status(0);assert(MP_Output(0,MR_LIFT,250));
 now++;can2.TSR=1u;used_mailboxes=0;MP_Service(now);can2.TSR=0;
 assert(can2_fault&&MP_Busy()&&MP_ReadyMask(now)==0);assert(!MP_Output(0,MR_EXTEND,250));
 assert(!MP_Reset());assert(!can2_fault&&MP_Busy());confirm_stopped(0);assert(MP_Reset());
 prepare_axis(0);
 /* An ISR/service gap cannot publish pre-gap RX as fresh, or restart motion. */
 refresh_status(0);assert(MP_Output(0,MR_LIFT,250));status_reply(5);poll_once(now+31u);
 assert(can2_fault&&MP_Busy()&&!(step_seen&1u));assert(!MP_Reset());confirm_stopped(0);assert(MP_Reset());
 /* FIFO overrun and bus-off also latch globally; explicit recovery never arms. */
 rx_overrun=true;poll_at(now+1u);assert(can2_fault&&MP_ReadyMask(now)==0);assert(MP_Reset());
 can2.ESR=CAN_ESR_BOFF;poll_at(now+1u);assert(can2_fault);can2.ESR=0;assert(MP_Reset());
 can2_fault=true;fail_init=true;assert(!MP_Reset()&&!can2_ready&&can2_fault);
 fail_init=false;assert(MP_Reset()&&can2_ready&&!can2_fault);
 assert(!step_moving&&!step_stopping&&!DM_Active(&yaw));
 /* Tick rollover preserves X read/stop deadlines. */
 poll_once(UINT32_MAX-20u);prepare_axis(0);assert(MP_Output(0,MR_LIFT,250));
 poll_at(now+10u);assert(MP_Output(0,MR_LIFT,0));confirm_stopped(0);assert(!MP_Fault());
 /* A completed DM TX error must survive an X priority stop on another mailbox. */
 poll_at(now+10u);assert(yaw_send(0,&read));
 unsigned dm_box=0;for(unsigned i=0;i<3;i++)if(pending[i]&&pending_owner[i]==1)dm_box=i;
 can2.TSR=CAN_TSR_RQCP0<<(8*dm_box);used_mailboxes&=~(1u<<dm_box);
 assert(step_stop(0));assert(can2_fault);
 assert(MP_Reset());
 /* A cancelled speed-read ceases to qualify old replies immediately. */
 assert(step_query(0,0x35,now));assert(speed_waiting[0]&&!speed_sent[0]);
 assert(yaw_send(0,&read));
 CanFrame_t extra={.ext=1,.id=0x600,.dlc=2,.data={0x3c,0x6b}};
 assert(can2_send(&extra,6,false));assert(HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)==0);
 assert(step_stop(0));assert(!speed_waiting[0]&&!speed_sent[0]);
 bool dm_pending=false,other_pending=false;
 for(unsigned i=0;i<3;i++){dm_pending|=pending[i]&&pending_owner[i]==1;other_pending|=pending[i]&&pending_owner[i]==6;}
 assert(dm_pending&&other_pending);poll_at(now+1u);
 assert(can1_sends==0);
 /* Read-only diagnostics: snapshot, one rotating query per call, >=25 ms apart. */
 MP_Diagnostics dg;unsigned ds=sends;memset(&dg,0xAA,sizeof dg);
 MP_GetDiagnostics(&dg,now);
 assert(sends==ds+1);
 assert(sent_frames[sends-1].ext&&sent_frames[sends-1].id==(uint32_t)step_id[0]<<8);
 assert(sent_frames[sends-1].dlc==2&&sent_frames[sends-1].data[0]==0x35&&sent_frames[sends-1].data[1]==0x6b);
 assert(speed_waiting[0]&&!speed_sent[0]);
 assert(!dg.port_fault&&!dg.can2_fault&&dg.step_stopping==0&&dg.zero_samples[0]==0&&dg.zero_samples[1]==0);
 assert(!dg.speed_valid&&!dg.pos_valid&&dg.speed_at[0]==0&&dg.pos_at[0]==0);
 assert(dg.yaw_state==(uint8_t)yaw.state&&dg.yaw_fault==(uint8_t)yaw.fault&&dg.yaw_last_rx==yaw.last_rx);
 assert(!step_moving&&!step_stopping); /* diagnostics never command motion */
 MP_GetDiagnostics(&dg,now);assert(sends==ds+1); /* rate limited */
 finish_all_tx();assert(speed_waiting[0]&&speed_sent[0]);
 {
  CanFrame_t sp={.ext=1,.id=(uint32_t)step_id[0]<<8,.dlc=5,.data={0x35,1,0,100,0x6b}};
  step_receive(&sp,now+1u);
 }
 assert(!speed_waiting[0]&&(diag_speed_valid&1u)&&diag_speed_rpm10[0]==-100&&diag_speed_at[0]==now+1u);
 assert(zero_samples[0]==0&&!step_stopping); /* cached outside stopping, never stop proof */
 poll_at(now+1u);
 MP_GetDiagnostics(&dg,now);assert((dg.speed_valid&1u)&&dg.speed_rpm10[0]==-100&&dg.speed_at[0]==now&&dg.moving_samples>0);
 /* Rotate to the axis-0 position read at the 25 ms boundary. */
 poll_at(now+24u);abort_owner(0);ds=sends;
 MP_GetDiagnostics(&dg,now);
 assert(sends==ds+1);
 assert(sent_frames[sends-1].ext&&sent_frames[sends-1].id==(uint32_t)step_id[0]<<8);
 assert(sent_frames[sends-1].dlc==2&&sent_frames[sends-1].data[0]==0x36&&sent_frames[sends-1].data[1]==0x6b);
 assert(pos_waiting[0]&&!pos_sent[0]);
 finish_all_tx();assert(pos_waiting[0]&&pos_sent[0]);
 {
  CanFrame_t p={.ext=1,.id=(uint32_t)step_id[0]<<8,.dlc=7,.data={0x36,1,0,0,0x30,0x39,0x6b}};
  CanFrame_t bad=p;
  bad.data[1]=2;step_receive(&bad,now+1u);              /* wrong sign */
  bad=p;bad.data[6]=0x6c;step_receive(&bad,now+1u);     /* wrong checksum */
  bad=p;bad.dlc=6;bad.data[5]=0x6b;step_receive(&bad,now+1u); /* wrong length */
  bad=(CanFrame_t){.ext=1,.id=(uint32_t)step_id[0]<<8,.dlc=5,.data={0x35,0,0,0,0x6b}};
  step_receive(&bad,now+1u);                            /* wrong reply type */
  assert(!(diag_pos_valid&1u));
  pos_waiting[0]=false;step_receive(&p,now+1u);         /* unsolicited */
  assert(!(diag_pos_valid&1u));
  pos_waiting[0]=true;pos_sent[0]=true;step_receive(&p,now+100u); /* stale */
  assert(!(diag_pos_valid&1u));
  pos_waiting[0]=true;pos_sent[0]=true;step_receive(&p,now+99u);  /* fresh + matched */
  assert((diag_pos_valid&1u)&&diag_pos_mag[0]==12345u&&diag_pos_negative[0]==1u&&diag_pos_at[0]==now+99u);
 }
 MP_GetDiagnostics(&dg,now);
 assert((dg.pos_valid&1u)&&dg.pos_mag[0]==12345u&&dg.pos_negative[0]==1u&&dg.pos_at[0]==now+99u);
 poll_at(now+1u);
 /* Cached speed diagnostics cannot satisfy a stop proof; two zero samples still required. */
 prepare_axis(0);assert(MP_Output(0,MR_LIFT,250));assert(MP_Output(0,MR_LIFT,0));
 assert(step_stopping&1u);
 for(unsigned k=0;k<20&&!speed_waiting[0];k++)poll_at(now+10u);
 assert(speed_waiting[0]);finish_all_tx();assert(speed_sent[0]);
 {
  CanFrame_t nz={.ext=1,.id=(uint32_t)step_id[0]<<8,.dlc=5,.data={0x35,0,0,50,0x6b}};
  step_receive(&nz,now+1u);
 }
 assert((diag_speed_valid&1u)&&diag_speed_rpm10[0]==50);
 assert((step_stopping&1u)&&zero_samples[0]==0);
 confirm_stopped(0);assert(!MP_Fault());
 /* An explicit reset invalidates every cached timestamp/valid bit. */
 assert(MP_Reset());unsigned rs=sends;
 MP_GetDiagnostics(&dg,now);assert(sends==rs+1);
 assert(!dg.speed_valid&&!dg.pos_valid&&dg.speed_at[0]==0&&dg.pos_at[0]==0);
 assert(dg.speed_rpm10[0]==0&&dg.pos_mag[0]==0);
 /* Read-only X PID fragments: strict address, sequence, deadline and checksum. */
 finish_all_tx();wheel_seen=15;
 for(unsigned i=0;i<4;i++){wheel_rpm[i]=0;wheel_at[i]=now;}
 assert(MP_QueryPid(1,now));
 assert(MP_Busy());assert(!MP_VerifyYawStopped(now));
 finish_all_tx();assert(pid_sent);
 uint8_t raw[17]={0,1,0xee,0xb0,0,1,0xee,0xb0,0,0,0x31,0x38,0,0,0,18,0x6b};
 for(unsigned packet=0;packet<3;packet++){
  CanFrame_t frame={.ext=1,.id=((uint32_t)step_id[0]<<8)|packet,.dlc=packet<2?8:4,.data={0x21}};
  memcpy(frame.data+1,raw+7*packet,frame.dlc-1);pid_receive(&frame,now+1u);
 }
 unsigned pa;uint32_t values[4],pat;assert(MP_GetPid(&pa,values,&pat));
 assert(!MP_Busy());
 assert(pa==1&&values[0]==126640&&values[1]==126640&&values[2]==12600&&values[3]==18);
 assert(!MP_QueryPid(0,now)&&!MP_QueryPid(3,now));
 /* RAM-only X28 preset preserves all fields except Ki, rejects stale/nonzero speed. */
 pid_axis=2;pid_valid=true;pid_values[2]=9600;pid_values[3]=36;
 assert(!MP_SetExtendKi(0,now));finish_all_tx();diag_speed_valid|=3;diag_speed_rpm10[0]=0;diag_speed_at[0]=now;diag_speed_rpm10[1]=1;diag_speed_at[1]=now;
 assert(!MP_SetExtendKi(18,now));diag_speed_rpm10[1]=0;
 for(unsigned i=0;i<4;i++)wheel_at[i]=now;
 stationary_samples[0]=stationary_samples[1]=2;yaw.have_feedback=true;yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;
 unsigned first=sends;assert(MP_SetExtendKi(127,now));assert(MP_Busy());assert(sends==first+3);
 uint8_t written[19];unsigned offset=0;
 for(unsigned k=0;k<3;k++){
  assert(sent_frames[first+k].id==(((uint32_t)step_id[1]<<8)|k)&&sent_frames[first+k].data[0]==0x4a);
  memcpy(written+offset,sent_frames[first+k].data+1,sent_frames[first+k].dlc-1);offset+=sent_frames[first+k].dlc-1;
 }
 assert(offset==19&&written[0]==0xc3&&written[1]==0&&written[10]==0&&written[11]==0&&written[12]==0x31&&written[13]==0x38&&written[17]==18&&written[18]==0x6b);
 CanFrame_t ack={.ext=1,.id=(uint32_t)step_id[1]<<8,.dlc=3,.data={0x4a,2,0x6b}};
 pid_receive(&ack,now+1);assert(!MP_GetPidWriteAck()&&MP_Busy());finish_all_tx();pid_receive(&ack,now+2);assert(MP_GetPidWriteAck()&&MP_Busy()&&MP_ReadyMask(now)==0);finish_all_tx();
 assert(!MP_EnableAxis(1,now));assert(!MP_Output(0,MR_EXTEND,100));
 for(unsigned i=0;i<4;i++)wheel_at[i]=now;
 assert(MP_QueryPid(2,now));finish_all_tx();raw[10]=0x31;raw[11]=0x38;raw[15]=18;
 for(unsigned packet=0;packet<3;packet++){
  CanFrame_t frame={.ext=1,.id=((uint32_t)step_id[1]<<8)|packet,.dlc=packet<2?8:4,.data={0x21}};
  memcpy(frame.data+1,raw+7*packet,frame.dlc-1);pid_receive(&frame,now+1u);
 }
 assert(!pid_unverified&&!MP_Busy());
 /* Restore from the lower preset and require the original full readback. */
 assert(MP_SetExtendKi(36,now));finish_all_tx();pid_receive(&ack,now+2);
 assert(MP_Busy());
 for(unsigned i=0;i<4;i++)wheel_at[i]=now;
 assert(MP_QueryPid(2,now));finish_all_tx();raw[10]=0x25;raw[11]=0x80;raw[15]=36;
 for(unsigned packet=0;packet<3;packet++){
  CanFrame_t frame={.ext=1,.id=((uint32_t)step_id[1]<<8)|packet,.dlc=packet<2?8:4,.data={0x21}};
  memcpy(frame.data+1,raw+7*packet,frame.dlc-1);pid_receive(&frame,now+3u);
 }
 assert(!MP_Busy()&&!pid_unverified&&pid_values[2]==9600&&pid_values[3]==36);
 /* Isolate the integral term without changing P, current limits or persistence. */
 assert(MP_SetExtendKi(128,now));finish_all_tx();pid_receive(&ack,now+2);
 assert(pid_expected_ki==0&&pid_expected_vkp==9600&&pid_unverified);
 assert(MP_QueryPid(2,now));finish_all_tx();raw[15]=0;
 for(unsigned packet=0;packet<3;packet++){
  CanFrame_t f={.ext=1,.id=((uint32_t)step_id[1]<<8)|packet,.dlc=packet<2?8:4,.data={0x21}};
  memcpy(f.data+1,raw+7*packet,f.dlc-1);pid_receive(&f,now+3u);
 }
 assert(!MP_Busy()&&pid_values[3]==0);
 assert(MP_SetExtendKi(36,now));finish_all_tx();pid_receive(&ack,now+2);
 assert(MP_QueryPid(2,now));finish_all_tx();raw[15]=36;
 for(unsigned packet=0;packet<3;packet++){
  CanFrame_t f={.ext=1,.id=((uint32_t)step_id[1]<<8)|packet,.dlc=packet<2?8:4,.data={0x21}};
  memcpy(f.data+1,raw+7*packet,f.dlc-1);pid_receive(&f,now+3u);
 }
 assert(!MP_Busy()&&pid_values[3]==36);
 /* A write with no ACK stays locked even when a later read matches its target. */
 assert(MP_SetExtendKi(18,now));finish_all_tx();
 pid_write_waiting=false;port_fault=true; /* Service timeout outcome. */
 assert(MP_Reset());assert(pid_unverified&&!pid_write_ack);
 assert(MP_QueryPid(2,now));finish_all_tx();raw[15]=18;
 for(unsigned packet=0;packet<3;packet++){
  CanFrame_t f={.ext=1,.id=((uint32_t)step_id[1]<<8)|packet,.dlc=packet<2?8:4,.data={0x21}};
  memcpy(f.data+1,raw+7*packet,f.dlc-1);pid_receive(&f,now+3u);
 }
 assert(MP_Busy()&&pid_unverified&&!pid_write_ack);
 diag_speed_valid=3;diag_speed_at[0]=diag_speed_at[1]=now;
 diag_speed_rpm10[0]=diag_speed_rpm10[1]=0;stationary_samples[0]=stationary_samples[1]=2;
 yaw.state=DM_DONE;yaw.have_feedback=true;yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;
 assert(MP_SetExtendKi(36,now));finish_all_tx();pid_receive(&ack,now+2);
 assert(MP_QueryPid(2,now));finish_all_tx();raw[15]=36;
 for(unsigned packet=0;packet<3;packet++){
  CanFrame_t f={.ext=1,.id=((uint32_t)step_id[1]<<8)|packet,.dlc=packet<2?8:4,.data={0x21}};
  memcpy(f.data+1,raw+7*packet,f.dlc-1);pid_receive(&f,now+3u);
 }
 assert(!MP_Busy()&&pid_write_ack&&pid_values[3]==36);
 /* Full X configuration is read-only and requires five complete fragments. */
 {
  finish_all_tx();for(unsigned i=0;i<4;i++)wheel_at[i]=now;
  assert(MP_QueryConfig(2,now));finish_all_tx();
  const uint8_t cfgraw[35]={0x25,0x18,0,1,1,2,2,0,16,1,0,0,4,0xb0,0x0b,0x80,0x0b,0xb8,3,0xe8,5,7,0,1,0,1,0,8,8,0x98,7,0xd0,0,8,0x6b};
  for(unsigned packet=0;packet<5;packet++){
   CanFrame_t frame={.ext=1,.id=((uint32_t)step_id[1]<<8)|packet,.dlc=8,.data={0x42}};
   memcpy(frame.data+1,cfgraw+7*packet,7);pid_receive(&frame,now+1);
  }
  uint8_t copied[35];unsigned a;uint32_t at;
  assert(MP_GetConfig(&a,copied,&at)&&a==2&&copied[3]==1&&copied[8]==16&&copied[9]==1);
  assert(MP_QueryConfig(2,now));finish_all_tx();
  CanFrame_t wrong={.ext=1,.id=((uint32_t)step_id[1]<<8)|1u,.dlc=8,.data={0x42}};
  pid_receive(&wrong,now+1);assert(!MP_GetConfig(&a,copied,&at));
 }
 /* Factory system snapshot is complete only after five ordered fragments. */
 {
  finish_all_tx();for(unsigned j=0;j<4;j++)wheel_at[j]=now;
  assert(MP_QuerySystem(2,now));assert(MP_Busy());finish_all_tx();
  assert(last_frame.dlc==3 && last_frame.data[0]==0x43 && last_frame.data[1]==0x7a);
  const uint8_t raw_system[35]={0x25,0x0c,0x5c,0x67,0,0,0,3,0x30,0xb5,0x43,0xeb,1,0,0,0x0e,0x10,0,0,0,0,0,0,0x0e,0x10,1,0,0,0,2,0,0x22,3,3,0x6b};
  uint8_t bytes[35];unsigned axis;uint32_t stamp;
  for(unsigned packet=0;packet<5;packet++){
   CanFrame_t f={.ext=1,.id=((uint32_t)step_id[1]<<8)|packet,.dlc=8,.data={0x43}};
   memcpy(f.data+1,raw_system+7*packet,7);pid_receive(&f,now+1);
   assert(MP_GetSystem(&axis,bytes,&stamp)==(packet==4));
  }
  assert(!MP_Busy()&&axis==2&&stamp==now+1&&!memcmp(bytes,raw_system,35));
  assert(MP_QuerySystem(2,now));finish_all_tx();
  CanFrame_t wrong={.ext=1,.id=((uint32_t)step_id[1]<<8)|1u,.dlc=8,.data={0x43}};
  pid_receive(&wrong,now+1);assert(!MP_GetSystem(&axis,bytes,&stamp));
 }
 /* ID6 phase-current telemetry requires its own fresh completed request. */
 {
  finish_all_tx();
  CanFrame_t current={.ext=1,.id=(uint32_t)step_id[1]<<8,.dlc=4,.data={0x27,0x01,0xf4,0x6b}};
  MP_Diagnostics d;
  assert(step_query(1,0x27,now));
  step_receive(&current,now);
  MP_GetDiagnostics(&d,now);
  assert(!d.extension_current_valid);
  finish_all_tx();
  current.id=(uint32_t)step_id[0]<<8;
  step_receive(&current,now+1);
  current.id=(uint32_t)step_id[1]<<8;
  current.data[3]=0;
  step_receive(&current,now+1);
  MP_GetDiagnostics(&d,now+1);
  assert(!d.extension_current_valid);
  current.data[3]=0x6b;
  step_receive(&current,now+2);
  current.data[2]=0;
  step_receive(&current,now+3);
  MP_GetDiagnostics(&d,now+3);
  assert(d.extension_current_valid && d.extension_current_ma==500 && d.extension_current_at==now+2);
  assert(step_query(1,0x27,now+3));
  finish_all_tx();
  step_receive(&current,now+103);
  MP_GetDiagnostics(&d,now+302);
  assert(!d.extension_current_valid && d.extension_current_at==now+2);
 }
 /* Read-only motor identity and winding query must match TX and deadline. */
 {
  finish_all_tx();for(unsigned j=0;j<4;j++)wheel_at[j]=now;
  assert(!MP_QueryMotorInfo(2,0x4a,now));
  assert(MP_QueryMotorInfo(2,0x20,now));
  CanFrame_t f={.id=(uint32_t)step_id[1]<<8,.ext=1,.dlc=6,.data={0x20,0x12,0x34,0x05,0x67,0x6b}};
  unsigned axis,opcode;uint8_t bytes[5];uint32_t stamp;
  pid_receive(&f,now);assert(!MP_GetMotorInfo(&axis,&opcode,bytes,&stamp));
  finish_all_tx();pid_receive(&f,now+1);
  assert(MP_GetMotorInfo(&axis,&opcode,bytes,&stamp)&&axis==2&&opcode==0x20&&bytes[0]==0x12&&stamp==now+1);
  assert(MP_QueryMotorInfo(2,0x31,now));finish_all_tx();
  pid_receive(&f,now+2);assert(!MP_GetMotorInfo(&axis,&opcode,bytes,&stamp));
  f.data[0]=0x31;f.dlc=4;f.data[3]=0x6b;
  pid_receive(&f,now+500);assert(!MP_GetMotorInfo(&axis,&opcode,bytes,&stamp));
  pid_waiting=false;
 }
 /* A real overspeed sample must trigger MCU-side stop, independent of PC. */
 prepare_axis(1);diag_pos_valid|=2;diag_speed_valid|=2;diag_pos_at[1]=diag_speed_at[1]=now;diag_speed_rpm10[1]=0;MP_SetParallelMonitor(true);assert(MP_Output(0,MR_EXTEND,150));
 speed_waiting[1]=speed_sent[1]=true;speed_request[1]=now;
 CanFrame_t fast={.ext=1,.id=(uint32_t)step_id[1]<<8,.dlc=5,.data={0x35,0,0,178,0x6b}};
 step_receive(&fast,now+1u);assert(MP_Fault()&&(step_stopping&2u)&&!(step_moving&2u));
 MP_SetParallelMonitor(false);confirm_stopped(1);assert(MP_Reset());
 /* Position outer correction is bounded and normalizes electrical direction. */
 parallel_monitor=true;step_reference_active=0;diag_pos_valid|=2;diag_speed_valid|=2;
 diag_pos_mag[1]=100;diag_pos_negative[1]=0;diag_pos_at[1]=diag_speed_at[1]=now;diag_speed_rpm10[1]=0;
 int reference=15;assert(step_reference(1,&reference,now)&&reference==15);
 reference=15;diag_pos_at[1]=diag_speed_at[1]=now+100;assert(step_reference(1,&reference,now+100)&&reference>=16&&reference<=17);
 reference=15;diag_pos_mag[1]=(uint32_t)(100+step_sign[1]*18);diag_pos_at[1]=now+200;
 assert(step_reference(1,&reference,now+200)&&reference==15);
 /* A velocity measured before the current position must not be projected
    across the newer position sample as if it described the intervening motion. */
 {
  uint32_t base=UINT32_MAX-150u;
  for(unsigned variant=0;variant<2;variant++){
   step_reference_active=0;
   diag_pos_mag[1]=100;diag_pos_negative[1]=0;
   diag_pos_at[1]=diag_speed_at[1]=base;diag_speed_rpm10[1]=0;
   reference=15;assert(step_reference(1,&reference,base));
   diag_pos_mag[1]=(uint32_t)(100+step_sign[1]*9);
   diag_pos_at[1]=base+100u;diag_speed_at[1]=base+50u;
   diag_speed_rpm10[1]=variant?(int16_t)(50*step_sign[1]):0;
   reference=15;
   assert(step_reference(1,&reference,base+200u));
   assert(reference>=16&&reference<=17&&fabsf(step_reference_error[1]-.9f)<.001f);
  }
 }
 diag_pos_at[1]=now+200;diag_speed_at[1]=now+200;diag_speed_rpm10[1]=0;
 extend_tracker.reference_deg=10;extend_tracker.last_ms=now+200;reference=15;assert(!step_reference(1,&reference,now+200)&&port_fault&&fault_reason==2);
 parallel_monitor=false;assert(MP_Reset());
 /* Mode comparison is RAM-only, exclusive, ACK-gated and readback-gated. */
 {
  finish_all_tx();wheel_seen=15;
  for(unsigned j=0;j<4;j++){wheel_at[j]=now;wheel_rpm[j]=0;}
  stationary_samples[0]=stationary_samples[1]=2;diag_speed_valid=3;
  diag_speed_at[0]=diag_speed_at[1]=now;diag_speed_rpm10[0]=diag_speed_rpm10[1]=0;
  step_seen=3;step_at[1]=now;step_health[1]=3;step_status[1]=1;
  yaw.state=DM_DONE;yaw.have_feedback=true;yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;
  config_valid=true;config_axis=2;config_bytes[3]=1;
  assert(MP_SetExtendMode(false,now));assert(MP_Busy()&&MP_ReadyMask(now)==0);
  const uint8_t open_command[]={0x46,0x69,0,0,0x6b};
  assert(last_frame.id==0x600&&last_frame.dlc==5&&!memcmp(last_frame.data,open_command,5));
  CanFrame_t ack={.id=0x600,.ext=1,.dlc=3,.data={0x46,2,0x6b}};
  step_receive(&ack,now);assert(MP_GetModeWriteState()==1);
  finish_all_tx();step_receive(&ack,now+1);assert(MP_GetModeWriteState()==2&&MP_Busy());
  assert(MP_QueryConfig(2,now));finish_all_tx();
  uint8_t cfg[35]={0x25,0x18,0,0,1,3,2,0,16,1,0,0,2,0x58,0x0b,0xb8,0x0b,0xb8,5,0x78,5,9,0,1,0,1,0,8,8,0x98,7,0xd0,0,8,0x6b};
  for(unsigned packet=0;packet<5;packet++){
   CanFrame_t f={.id=0x600|packet,.ext=1,.dlc=8,.data={0x42}};
   memcpy(f.data+1,cfg+7*packet,7);pid_receive(&f,now+2);
  }
  assert(!MP_Busy()&&MP_GetModeWriteState()==0&&config_bytes[3]==0);
  assert(MP_SetExtendMode(true,now));finish_all_tx();step_receive(&ack,now+1);
  assert(MP_Busy());assert(MP_QueryConfig(2,now));finish_all_tx();cfg[3]=1;
  for(unsigned packet=0;packet<5;packet++){
   CanFrame_t f={.id=0x600|packet,.ext=1,.dlc=8,.data={0x42}};
   memcpy(f.data+1,cfg+7*packet,7);pid_receive(&f,now+2);
  }
  assert(!MP_Busy()&&MP_GetModeWriteState()==0&&config_bytes[3]==1);
  assert(MP_QueryMotorInfo(2,0x1a,now));finish_all_tx();
  CanFrame_t options={.id=0x600,.ext=1,.dlc=4,.data={0x1a,0,4,0x6b}};
  pid_receive(&options,now+1);
  unsigned axis,opcode;uint32_t at;uint8_t bytes[5];
  assert(MP_GetMotorInfo(&axis,&opcode,bytes,&at)&&MP_GetMotorInfoSize()==3&&bytes[1]==4);
  /* X firmware rigidity is a four-byte read-only value (manual p90). */
  assert(MP_QueryMotorInfo(2,0x23,now));finish_all_tx();
  CanFrame_t rigidity={.id=0x600,.ext=1,.dlc=6,.data={0x23,0,0,1,0x84,0x6b}};
  pid_receive(&rigidity,now+1);
  assert(MP_GetMotorInfo(&axis,&opcode,bytes,&at)&&opcode==0x23&&
         MP_GetMotorInfoSize()==5&&bytes[2]==1&&bytes[3]==0x84);
  assert(!MP_SetExtendRigidity(389,now));
  assert(MP_SetExtendRigidity(388,now));
  assert(MP_Busy()&&MP_ReadyMask(now)==0);
  const uint8_t rigidity_command[]={0x4b,0x57,0,0,0,1,0x84,0x6b};
  assert(last_frame.id==0x600&&last_frame.dlc==8&&!memcmp(last_frame.data,rigidity_command,8));
  ack.data[0]=0x4b;step_receive(&ack,now);assert(MP_GetModeWriteState()==1);
  finish_all_tx();step_receive(&ack,now+1);assert(MP_GetModeWriteState()==2);
  assert(MP_QueryMotorInfo(2,0x23,now));finish_all_tx();
  rigidity.data[3]=6;rigidity.data[4]=0x18;pid_receive(&rigidity,now+1);
  assert(MP_Busy()); /* Wrong readback must retain the admission lock. */
  assert(!MP_SetExtendMode(true,now)); /* A different parameter cannot replace this lock. */
  assert(MP_QueryMotorInfo(2,0x23,now));finish_all_tx();
  rigidity.data[3]=1;rigidity.data[4]=0x84;pid_receive(&rigidity,now+1);
  assert(!MP_Busy()&&MP_GetModeWriteState()==0);
  /* Negative ACK requires a same-parameter retry with a new ACK and readback. */
  assert(MP_SetExtendRigidity(1560,now));finish_all_tx();ack.data[1]=0xe2;
  step_receive(&ack,now+1);assert(port_fault&&mode_unverified&&!mode_waiting);
  port_fault=false; /* Model recovery after the fresh standstill checks. */
  assert(MP_QueryMotorInfo(2,0x23,now));finish_all_tx();
  rigidity.data[3]=6;rigidity.data[4]=0x18;pid_receive(&rigidity,now+1);
  assert(MP_Busy()); /* A matching reply alone is insufficient after a negative ACK. */
  assert(MP_SetExtendRigidity(1560,now));finish_all_tx();ack.data[1]=2;
  step_receive(&ack,now+1);assert(MP_QueryMotorInfo(2,0x23,now));finish_all_tx();
  pid_receive(&rigidity,now+1);assert(!MP_Busy());
 }
 /* One-shot ID6 maintenance calibration is exclusive until fresh parked proof. */
 {
  finish_all_tx();wheel_seen=15;
  for(unsigned j=0;j<4;j++){wheel_at[j]=now;wheel_rpm[j]=0;}
  stationary_samples[0]=stationary_samples[1]=2;diag_speed_valid=3;
  diag_speed_at[0]=diag_speed_at[1]=now;diag_speed_rpm10[0]=diag_speed_rpm10[1]=0;
  step_seen=3;step_at[1]=now;step_health[1]=3;step_status[1]=1;
  yaw.state=DM_DONE;yaw.have_feedback=true;yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;
  assert(MP_StartCalibration(now));assert(MP_Busy()&&MP_ReadyMask(now)==0);
  assert(!MP_StartCalibration(now)&&!MP_Reset()&&!MP_EnableAxis(1,now));
  assert(!MP_QueryPid(2,now)&&!MP_VerifyYawStopped(now));
  assert(last_frame.id==0x600&&last_frame.dlc==3&&last_frame.data[0]==6&&last_frame.data[1]==0x45&&last_frame.data[2]==0x6b);
  MP_CalibrationStatus status;
  CanFrame_t ack={.ext=1,.id=0x600,.dlc=3,.data={6,2,0x6b}};
  step_receive(&ack,now);MP_GetCalibration(&status,now);assert(!status.ack&&!status.tx_complete);
  finish_all_tx();step_receive(&ack,now+1);MP_GetCalibration(&status,now+1);
  assert(status.ack==2&&status.tx_complete&&status.active);
  now+=29999u;diag_speed_at[1]=step_at[1]=now;stationary_samples[1]=2;diag_speed_valid|=2;step_seen|=2;
  calibration_progress(now);assert(MP_Busy());
  now+=5000u;diag_speed_at[1]=step_at[1]=now;
  calibration_progress(now);MP_GetCalibration(&status,now);
  assert(!status.active&&status.state==3&&!MP_Busy());assert(!MP_StartCalibration(now));
  /* Negative ACKs, including ones arriving after US, retain the full lock. */
  for(unsigned late=0;late<2;late++){
   calibration_active=true;calibration_state=2;calibration_tx_complete=true;
   calibration_ack=2;calibration_aborting=calibration_quiet=false;calibration_started=now;
   if(late)MP_StopAll();
   ack.data[1]=0xe2;step_receive(&ack,now);finish_all_tx();
   MP_GetCalibration(&status,now);
   assert(status.state==4&&status.active&&port_fault&&!MP_Reset());
   confirm_stopped(1);
   now=calibration_started+29999u;step_seen|=2;diag_speed_valid|=2;
   diag_speed_rpm10[1]=0;stationary_samples[1]=2;
   step_health[1]=3;step_status[1]=1;diag_speed_at[1]=step_at[1]=now;
   calibration_progress(now);assert(MP_Busy()&&!MP_Reset());
   now+=5000u;diag_speed_at[1]=step_at[1]=now;
   calibration_progress(now);MP_GetCalibration(&status,now);
   assert(!status.active&&status.state==4&&port_fault);assert(MP_Reset());
  }
  /* A missing completion latches failure and retains the admission lock. */
  calibration_active=true;calibration_state=1;calibration_ack=0;calibration_aborting=false;
  calibration_started=now;calibration_quiet=false;diag_speed_valid=0;
  now+=120000u;calibration_progress(now);MP_GetCalibration(&status,now);
  assert(status.state==4&&status.active&&port_fault&&MP_Busy()&&(step_stopping&2u));
  /* Native session teardown is simulated before returning to unrelated tests. */
  calibration_active=false;finish_all_tx();confirm_stopped(1);assert(MP_Reset());
 }
 /* Recovery may rebuild disabled yaw proof while PID remains unverified. */
 pid_unverified=true;pid_expected_ki=18;pid_write_waiting=false;
 for(unsigned i=0;i<4;i++){wheel_at[i]=now;wheel_rpm[i]=0;}wheel_seen=15;
 assert(MP_Busy());assert(MP_VerifyYawStopped(now));assert(yaw.prepare_only&&DM_Active(&yaw));
 assert(pid_unverified); /* A static probe alone must not authorize motion. */
 test_yaw_trace();
 puts("PASS shared CAN2: X units/IDs, filters, reply isolation, owner aborts, stop retries, TX errors, gaps, overflow, bus-off; servo regression");return 0;
}

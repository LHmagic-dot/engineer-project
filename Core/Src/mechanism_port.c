#include "mechanism_port.h"
#include "mechanism_remote.h"
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"
#include "actuator_frames.h"
#include "dm_j4310_yaw_guard.h"
#include <string.h>
#include <math.h>
/* Sole CAN2 owner: standard DM frames and extended ZDT X frames share hardware. */
static CAN_HandleTypeDef mechanism_can2;
static DM_Controller yaw;
static bool can2_ready,pwm_ready,port_fault,can2_fault;
static bool pending[3];static uint32_t pending_at[3];static uint8_t pending_owner[3],pending_command[3];
static uint8_t wheel_seen,step_seen,step_health[2],step_status[2];
static uint32_t wheel_at[4],step_at[2],last_query;
static uint16_t wheel_rpm[4];
static uint8_t step_moving,step_stopping,servo_started;
static uint32_t step_run_at[2];
static bool parallel_monitor;
static uint8_t step_enabling,step_enable_sent;
static uint8_t step_prepared; /* Confirmed by this MCU session, never inferred from enabled status. */
static uint32_t enable_started[2],enable_written[2];
static uint8_t zero_samples[2];
static uint32_t stop_started[2],stop_retry[2],zero_at[2];
static uint8_t servo_stopping;static uint32_t servo_stop_at[3];
static bool yaw_probe_seen;static uint32_t yaw_probe_at,yaw_probe_tx;
static bool yaw_probe_waiting;
static bool status_waiting[2],speed_waiting[2],status_sent[2],speed_sent[2];
static bool pos_waiting[2],pos_sent[2];
static uint32_t status_request[2],speed_request[2],pos_request[2];
static uint8_t diag_speed_valid,diag_pos_valid;
static int16_t diag_speed_rpm10[2];
static uint32_t diag_speed_at[2],diag_pos_at[2],diag_pos_mag[2];
static uint8_t diag_pos_negative[2];
static unsigned query_slot,diag_query_slot;
static uint32_t diag_query_at;
static bool have_diag_query;
static bool have_service;static uint32_t last_service;
static const uint16_t neg_pin[6]={RC_YAW_NEG_PIN,RC_LIFT_NEG_PIN,RC_EXTEND_NEG_PIN,RC_GRIPPER_NEG_PIN,RC_TRIM_NEG_PIN,RC_CAROUSEL_NEG_PIN};
static const uint16_t pos_pin[6]={RC_YAW_POS_PIN,RC_LIFT_POS_PIN,RC_EXTEND_POS_PIN,RC_GRIPPER_POS_PIN,RC_TRIM_POS_PIN,RC_CAROUSEL_POS_PIN};
static const uint8_t step_id[2]={RC_LIFT_CAN_ID,RC_EXTEND_CAN_ID};
static const int step_sign[2]={RC_LIFT_DIRECTION,RC_EXTEND_DIRECTION};
static const unsigned servo_kind[3]={RC_GRIPPER_SERVO_KIND,RC_TRIM_SERVO_KIND,RC_CAROUSEL_SERVO_KIND};
static const uint16_t neutral[3]={RC_GRIPPER_NEUTRAL_US,RC_TRIM_NEUTRAL_US,RC_CAROUSEL_NEUTRAL_US};
static void pwm_compare(unsigned i,uint16_t pulse){if(i==0)TIM4->CCR1=pulse;else if(i==1)TIM4->CCR2=pulse;else TIM4->CCR3=pulse;}
static bool limits_valid(unsigned a){
 uint16_t n=neg_pin[a],p=pos_pin[a];
 if(!n||!p||(n&(n-1u))||(p&(p-1u))||(n&p))return false;
 for(unsigned i=0;i<6;i++)if(i!=a && ((n|p)&(neg_pin[i]|pos_pin[i])))return false;
 return true;
}
static bool step_addressed(unsigned i){
 return (i==0 ? RC_LIFT_X_CAN_CONFIRMED:RC_EXTEND_X_CAN_CONFIRMED) &&
 step_id[i]>4 && step_id[0]!=step_id[1];
}
static bool manual_without_external_limits(unsigned axis){
 return axis<3u && (RC_MANUAL_COMMISSIONING_AXES_MASK&(1u<<axis)) && !neg_pin[axis] && !pos_pin[axis];
}
static bool step_configured(unsigned i){
 bool verified_limits=(i==0?RC_LIFT_LIMITS_DIRECTION_AND_LOAD_VERIFIED:RC_EXTEND_LIMITS_DIRECTION_AND_LOAD_VERIFIED) && limits_valid(i+1);
 return step_addressed(i) && (verified_limits||manual_without_external_limits(i+1)) &&
 (step_sign[i]==1||step_sign[i]==-1) && RC_AXIS_SPEED_LIMIT_RPM10>0 && RC_AXIS_SPEED_LIMIT_RPM10<=100;
}
static bool yaw_configured(void){return (RC_YAW_24V_WIRING_AND_ENVELOPE_VERIFIED && limits_valid(MR_YAW))||manual_without_external_limits(MR_YAW);}
static void diag_invalidate(void){
 diag_speed_valid=diag_pos_valid=0;
 memset(diag_speed_rpm10,0,sizeof diag_speed_rpm10);
 memset(diag_speed_at,0,sizeof diag_speed_at);
 memset(diag_pos_at,0,sizeof diag_pos_at);
 memset(diag_pos_mag,0,sizeof diag_pos_mag);
 memset(diag_pos_negative,0,sizeof diag_pos_negative);
}
static void diag_reset_tracking(void){
 diag_invalidate();
 diag_query_slot=0;diag_query_at=0;have_diag_query=false;
}
static void collect_tx_completions(void){
 uint32_t snapshot=mechanism_can2.Instance->TSR,clear=0;
 for(unsigned i=0;i<3;i++){
  uint32_t done=CAN_TSR_RQCP0<<(8*i),ok=CAN_TSR_TXOK0<<(8*i);
  if(!(snapshot&done))continue;
  clear|=done;
  if(pending[i]){
   pending[i]=false;if(!(snapshot&ok))can2_fault=true;
   else for(unsigned a=0;a<2;a++)if(pending_owner[i]==step_id[a]){
    if(pending_command[i]==0x3c)status_sent[a]=true;
    if(pending_command[i]==0x35)speed_sent[a]=true;
    if(pending_command[i]==0x36)pos_sent[a]=true;
   }
  }
 }
 if(clear)WRITE_REG(mechanism_can2.Instance->TSR,clear);
}
static void abort_owner(uint8_t owner){
 if(!can2_ready)return;
 uint32_t mask=0;
 for(unsigned i=0;i<3;i++)if(pending[i]&&(!owner||pending_owner[i]==owner)){
  mask|=1u<<i;pending[i]=false;
  for(unsigned a=0;a<2;a++)if(pending_owner[i]==step_id[a]){
   if(pending_command[i]==0x3c){status_waiting[a]=false;status_sent[a]=false;}
   if(pending_command[i]==0x35){speed_waiting[a]=false;speed_sent[a]=false;}
   if(pending_command[i]==0x36){pos_waiting[a]=false;pos_sent[a]=false;}
  }
 }
 if(mask){
  uint32_t request=0;for(unsigned i=0;i<3;i++)if(mask&(1u<<i))request|=CAN_TSR_ABRQ0<<(8*i);
  /* TSR has W1C completion bits. HAL's read/modify/write abort can erase another
   * drive's TX result; write only ABRQ bits and leave other completions intact. */
  WRITE_REG(mechanism_can2.Instance->TSR,request);
 }
}
static bool can2_send(const CanFrame_t *f,uint8_t owner,bool stop){
 if(!can2_ready||!f||f->dlc>8||f->rtr)return false;
 collect_tx_completions();
 if(!stop&&can2_fault)return false;
 if(stop)abort_owner(owner);
 collect_tx_completions();
 if(!HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2))return false;
 CAN_TxHeaderTypeDef h={0};h.StdId=f->id;h.ExtId=f->id;h.IDE=f->ext?CAN_ID_EXT:CAN_ID_STD;h.RTR=CAN_RTR_DATA;h.DLC=f->dlc;
 uint32_t box;
 if(HAL_CAN_AddTxMessage(&mechanism_can2,&h,f->data,&box)!=HAL_OK)return false;
 for(unsigned i=0;i<3;i++)if(box==(1u<<i)){pending[i]=true;pending_owner[i]=owner;pending_command[i]=f->data[0];pending_at[i]=HAL_GetTick();}
 return true;
}
static bool yaw_send(void *context,const DM_Frame *f){
 (void)context;
 if(!yaw_configured()||!f||f->id>0x7ff||(f->len!=4&&f->len!=8))return false;
 bool stop=f->len==8 && f->data[7]==0xfd;
 for(unsigned i=0;i<7 && stop;i++)stop=f->data[i]==0xff;
 CanFrame_t frame={.id=f->id,.dlc=f->len};memcpy(frame.data,f->data,f->len);
 return can2_send(&frame,1,stop);
}
static bool step_stop(unsigned i){
 CanFrame_t f={.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=4,.data={0xfe,0x98,0,0x6b}};
 return can2_send(&f,step_id[i],true);
}
static bool step_query(unsigned i,uint8_t command,uint32_t now){
 /* Leave one hardware mailbox available for motion/stop commands. */
 if(!can2_ready||HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)<=1u)return false;
 bool *waiting;uint32_t *requested;
 if(command==0x3c){waiting=&status_waiting[i];requested=&status_request[i];}
 else if(command==0x36){waiting=&pos_waiting[i];requested=&pos_request[i];}
 else {waiting=&speed_waiting[i];requested=&speed_request[i];}
 if(*waiting&&(uint32_t)(now-*requested)<100u)return false;
 CanFrame_t f={.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=2,.data={command,0x6b}};
 if(!can2_send(&f,step_id[i],false))return false;
 if(command==0x3c)status_sent[i]=false;else if(command==0x36)pos_sent[i]=false;else speed_sent[i]=false;
 *waiting=true;*requested=now;return true;
}
static bool init_can2(void){
 if(!RC_CAN2_PB13_PB12_CONFIRMED || (RC_CAN2_COMMON_BITRATE!=500000u&&RC_CAN2_COMMON_BITRATE!=1000000u) || HAL_RCC_GetPCLK1Freq()!=42000000u)return false;
 __HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_CAN1_CLK_ENABLE();__HAL_RCC_CAN2_CLK_ENABLE();
 GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_12|GPIO_PIN_13;g.Mode=GPIO_MODE_AF_PP;g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;g.Alternate=GPIO_AF9_CAN2;HAL_GPIO_Init(GPIOB,&g);
 memset(&mechanism_can2,0,sizeof mechanism_can2);
 mechanism_can2.Instance=CAN2;mechanism_can2.Init.Prescaler=RC_CAN2_COMMON_BITRATE==500000u?6u:3u;mechanism_can2.Init.Mode=CAN_MODE_NORMAL;
 mechanism_can2.Init.SyncJumpWidth=CAN_SJW_1TQ;mechanism_can2.Init.TimeSeg1=CAN_BS1_11TQ;mechanism_can2.Init.TimeSeg2=CAN_BS2_2TQ;
 mechanism_can2.Init.ReceiveFifoLocked=ENABLE;mechanism_can2.Init.TransmitFifoPriority=ENABLE;
 mechanism_can2.Init.AutoRetransmission=ENABLE; /* NART=0; CAN1 does the same. */
 if(HAL_CAN_Init(&mechanism_can2)!=HAL_OK)return false;
 CAN_FilterTypeDef f={0};f.FilterBank=14;f.SlaveStartFilterBank=14;f.FilterMode=CAN_FILTERMODE_IDMASK;f.FilterScale=CAN_FILTERSCALE_32BIT;
 f.FilterIdHigh=RC_YAW_MASTER_ID<<5;f.FilterMaskIdHigh=0xffe0;f.FilterMaskIdLow=6;f.FilterFIFOAssignment=CAN_FILTER_FIFO0;f.FilterActivation=ENABLE;
 if(HAL_CAN_ConfigFilter(&mechanism_can2,&f)!=HAL_OK)return false;
 for(unsigned i=0;i<2;i++){
  uint32_t bits=((uint32_t)step_id[i]<<11)|4u; /* (extended ID << 3) | IDE */
  f.FilterBank=15u+i;f.FilterIdHigh=bits>>16;f.FilterIdLow=bits&0xffffu;
  f.FilterMaskIdHigh=0xffffu;f.FilterMaskIdLow=0xfffeu; /* exact ID, IDE, RTR */
  if(HAL_CAN_ConfigFilter(&mechanism_can2,&f)!=HAL_OK)return false;
 }
 return HAL_CAN_Start(&mechanism_can2)==HAL_OK;
}
static bool init_pwm(void){
 if(!RC_SERVO_PD12_PD13_PD14_VERIFIED||!RC_SERVO_SIGNAL_LOSS_STOPS_VERIFIED)return false;
 uint32_t mask=0;
 for(unsigned i=0;i<3;i++){uint16_t us;if(servo_kind[i]==1 && limits_valid(i+3) && AF_ContinuousPwm(neutral[i],RC_SERVO_SPAN_US,0,&us))mask|=GPIO_PIN_12<<i;}
 if(!mask)return false;
 __HAL_RCC_GPIOD_CLK_ENABLE();__HAL_RCC_TIM4_CLK_ENABLE();
 uint32_t clock=HAL_RCC_GetPCLK1Freq();if((RCC->CFGR&RCC_CFGR_PPRE1)!=0)clock*=2;
 if(clock%1000000u)return false;
 TIM4->CR1=0;TIM4->CCER=0;TIM4->PSC=clock/1000000u-1u;TIM4->ARR=19999;
 TIM4->CCMR1=(6u<<4)|(1u<<3)|(6u<<12)|(1u<<11);
 TIM4->CCMR2=(6u<<4)|(1u<<3);
 for(unsigned i=0;i<3;i++)if(mask&(GPIO_PIN_12<<i)){
  pwm_compare(i,neutral[i]);
 }
 TIM4->EGR=TIM_EGR_UG;TIM4->CR1=TIM_CR1_ARPE|TIM_CR1_CEN;
 /* AF pins and channels are activated only by an explicitly armed first jog. */
 return true;
}
void MP_Init(void){
 /* Boot must never expose a previous session's cached feedback as live. */
 diag_reset_tracking();
 memset(pos_waiting,0,sizeof pos_waiting);memset(pos_sent,0,sizeof pos_sent);memset(pos_request,0,sizeof pos_request);
 DM_Config c={RC_YAW_CAN_ID,RC_YAW_MASTER_ID,0.1f,10.0f,0.5f,0.10f,RC_YAW_24V_VARIANT_CONFIRMED!=0};DM_Init(&yaw,c,yaw_send,0);
 uint16_t pins=0;for(unsigned a=0;a<6;a++)if(limits_valid(a))pins|=neg_pin[a]|pos_pin[a];
 if(pins){__HAL_RCC_GPIOE_CLK_ENABLE();GPIO_InitTypeDef g={0};g.Pin=pins;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_PULLUP;HAL_GPIO_Init(RC_LIMIT_GPIO,&g);}
 can2_ready=init_can2();
 can2_fault=RC_CAN2_COMMON_BITRATE!=0u&&!can2_ready;
 pwm_ready=init_pwm();
}
void MP_Limits(uint8_t *neg,uint8_t *pos){
 *neg=*pos=0;
 for(unsigned a=0;a<6;a++){
  if(manual_without_external_limits(a))continue;
  if(!limits_valid(a)||HAL_GPIO_ReadPin(RC_LIMIT_GPIO,neg_pin[a])!=GPIO_PIN_RESET)*neg|=(uint8_t)(1u<<a);
  if(!limits_valid(a)||HAL_GPIO_ReadPin(RC_LIMIT_GPIO,pos_pin[a])!=GPIO_PIN_RESET)*pos|=(uint8_t)(1u<<a);
 }
}
uint8_t MP_ReadyMask(uint32_t now){
 if(port_fault||can2_fault)return 0;
 bool bus_ok=can2_ready && !(mechanism_can2.Instance->ESR&(CAN_ESR_BOFF|CAN_ESR_EPVF));
 uint8_t mask=bus_ok && yaw_configured() && yaw.state!=DM_FAULT &&
  (DM_Active(&yaw)||(yaw_probe_seen&&(uint32_t)(now-yaw_probe_at)<500u)) ? 1u:0u;
 for(unsigned i=0;i<2;i++)if(bus_ok&&!(step_stopping&(1u<<i))&&!(step_enabling&(1u<<i))&&step_configured(i)&&(step_prepared&(1u<<i))&&(step_seen&(1u<<i))&&(uint32_t)(now-step_at[i])<300u &&
   AF_ZdtHealthy(step_health[i],step_status[i]))mask|=(uint8_t)(1u<<(i+1));
 for(unsigned i=0;i<3;i++)if(pwm_ready&&servo_kind[i]==1&&neutral[i]>=1000&&neutral[i]<=2000&&limits_valid(i+3))mask|=(uint8_t)(1u<<(i+3));
 return mask;
}
bool MP_ChassisStill(uint32_t now){
 if(!CanBridge_IsOpen()||wheel_seen!=15)return false;
 for(unsigned i=0;i<4;i++)if(wheel_rpm[i]!=0||(uint32_t)(now-wheel_at[i])>=300u)return false;
 return true;
}
bool MP_ChassisStoppedSince(uint32_t now,uint32_t since){
 if(!MP_ChassisStill(now))return false;
 for(unsigned i=0;i<4;i++)if((uint32_t)(wheel_at[i]-since)>=0x80000000u)return false;
 return true;
}
bool MP_Output(void *context,unsigned axis,int16_t effort){
 (void)context;if(axis>=6)return false;
 uint32_t now=HAL_GetTick();uint8_t neg,pos;MP_Limits(&neg,&pos);
 if(effort && (!(MP_ReadyMask(now)&(1u<<axis)) || (effort<0 && (neg&(1u<<axis))) || (effort>0 && (pos&(1u<<axis)))))return false;
 if(axis==MR_YAW){
  if(!can2_ready||!yaw_configured())return effort==0;
  if(!effort&&parallel_monitor&&yaw.manual&&yaw.state>=DM_PRECHECK&&yaw.state<=DM_WAIT_ENABLED)
   return DM_CancelManual(&yaw,now);
  return DM_ManualJog(&yaw,(float)effort*0.0001f,now);
 }
 if(axis==MR_LIFT||axis==MR_EXTEND){
  unsigned i=axis-1;if(!step_configured(i))return effort==0;
  if(!effort){
   if(!(step_stopping&(1u<<i))){stop_started[i]=now;zero_samples[i]=0;speed_waiting[i]=false;step_stopping|=(uint8_t)(1u<<i);}
   step_moving&=(uint8_t)~(1u<<i);stop_retry[i]=now;
   return step_stop(i);
  }
  int rpm10=(int)effort*RC_AXIS_SPEED_LIMIT_RPM10/1000;
  if(!rpm10)rpm10=effort<0?-1:1;
  CanFrame_t f={.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=8};
  if(!AF_ZdtXSpeed((int16_t)(rpm10*step_sign[i]),RC_AXIS_ACCEL_RPM_S,f.data))return false;
  bool sent=can2_send(&f,step_id[i],false);if(sent){if(!(step_moving&(1u<<i)))step_run_at[i]=now;step_moving|=(uint8_t)(1u<<i);}return sent;
 }
 unsigned i=axis-3;uint16_t pulse;
 if(!pwm_ready||servo_kind[i]!=1)return effort==0;
 if(!AF_ContinuousPwm(neutral[i],RC_SERVO_SPAN_US,effort,&pulse))return false;
 pwm_compare(i,pulse);
 if(!(TIM4->CCER&0x111u)){TIM4->CNT=0;TIM4->EGR=TIM_EGR_UG;}
 GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_12<<i;g.Mode=GPIO_MODE_AF_PP;g.Speed=GPIO_SPEED_FREQ_LOW;g.Alternate=GPIO_AF2_TIM4;HAL_GPIO_Init(GPIOD,&g);
 TIM4->CCER|=1u<<(4*i);servo_started|=(uint8_t)(1u<<i);
 if(!effort){if(!(servo_stopping&(1u<<i)))servo_stop_at[i]=now;servo_stopping|=(uint8_t)(1u<<i);}
 else servo_stopping&=(uint8_t)~(1u<<i);
 return true;
}
void MP_OnCan(const CanFrame_t *f,uint32_t now){
 /* CAN1 callback: wheels only. CAN2 feedback is dispatched solely by MP_Service. */
 if(!f->ext||f->rtr||(f->id&255u)||f->id>0xffffu||!f->dlc||f->dlc>8||f->data[f->dlc-1]!=0x6b)return;
 unsigned id=f->id>>8;
 if(id>=1&&id<=4&&f->dlc==5&&f->data[0]==0x35&&f->data[1]<=1){unsigned i=id-1;wheel_seen|=(uint8_t)(1u<<i);wheel_at[i]=now;wheel_rpm[i]=(uint16_t)((f->data[2]<<8)|f->data[3]);}
}
static void step_receive(const CanFrame_t *f,uint32_t now){
 if(!f->ext||f->rtr||(f->id&255u)||!f->dlc||f->dlc>8||f->data[f->dlc-1]!=0x6b)return;
 for(unsigned i=0;i<2;i++)if(step_addressed(i)&&f->id==((uint32_t)step_id[i]<<8)){
  /* Manual pp40/43: 02 accepted; 12/22 inhibited at zero/limit; E2/EE rejected.
   * Fail closed on any non-02 F6/FE response, never treat it as stop proof. */
  if(f->dlc==3&&(f->data[0]==0xf6||f->data[0]==0xfe||f->data[0]==0xf3)&&
     f->data[1]!=0x02&&((step_moving|step_stopping|step_enabling)&(1u<<i)))port_fault=true;
  if(f->dlc==4&&f->data[0]==0x3c&&status_waiting[i]&&status_sent[i]&&(uint32_t)(now-status_request[i])<100u){
   status_waiting[i]=false;step_seen|=(uint8_t)(1u<<i);step_at[i]=now;step_health[i]=f->data[1];step_status[i]=f->data[2];
   if(!AF_ZdtHealthy(step_health[i],step_status[i]))step_prepared&=(uint8_t)~(1u<<i);
  }
  /* 0x36 position: sign 0/1, 32-bit big-endian magnitude in 0.1 deg, 6B checksum, length 7.
   * Unsolicited, stale, wrong-sign, wrong-length and bad-checksum frames never update the cache. */
  if(f->dlc==7&&f->data[0]==0x36&&f->data[1]<=1&&pos_waiting[i]&&pos_sent[i]&&(uint32_t)(now-pos_request[i])<100u){
   pos_waiting[i]=false;
   diag_pos_mag[i]=((uint32_t)f->data[2]<<24)|((uint32_t)f->data[3]<<16)|((uint32_t)f->data[4]<<8)|(uint32_t)f->data[5];
   diag_pos_negative[i]=f->data[1];diag_pos_at[i]=now;diag_pos_valid|=(uint8_t)(1u<<i);
  }
  int16_t rpm10;
  if(speed_waiting[i]&&speed_sent[i]&&(uint32_t)(now-speed_request[i])<100u&&AF_ZdtXReadSpeed(f->data,f->dlc,&rpm10)){
   speed_waiting[i]=false;
   /* Live speed diagnostics update outside stopping; they are not stop proof. */
   diag_speed_rpm10[i]=rpm10;diag_speed_at[i]=now;diag_speed_valid|=(uint8_t)(1u<<i);
   if(step_stopping&(1u<<i)){
    if(rpm10)zero_samples[i]=0;
    else if((uint32_t)(now-stop_started[i])>=100u && (uint32_t)(now-stop_started[i])<0x80000000u && (!zero_samples[i]||(uint32_t)(now-zero_at[i])>=40u)){
     zero_at[i]=now;if(++zero_samples[i]>=2)step_stopping&=(uint8_t)~(1u<<i);
    }
   }
  }
 }
}
void MP_SetParallelMonitor(bool enabled){parallel_monitor=enabled;}
uint8_t MP_StoppedMask(uint32_t now){
 uint8_t result=(yaw.state==DM_IDLE||yaw.state==DM_DONE)?1u:0u;
 for(unsigned i=0;i<2;i++)if((step_prepared&(1u<<i))&&!((step_moving|step_stopping|step_enabling)&(1u<<i)) &&
  (step_seen&(1u<<i))&&(uint32_t)(now-step_at[i])<300u)result|=(uint8_t)(1u<<(i+1));
 return result;
}
bool MP_Busy(void){return DM_Active(&yaw)||step_stopping!=0||step_enabling!=0||servo_stopping!=0;}
bool MP_Fault(void){return port_fault||can2_fault||yaw.state==DM_FAULT;}
bool MP_Reset(void){
 step_prepared=0;
 if(step_moving||step_enabling||servo_stopping||DM_Active(&yaw))return false;
 if(can2_fault||(can2_ready&&(mechanism_can2.Instance->ESR&(CAN_ESR_BOFF|CAN_ESR_EPVF)))){
  if(can2_ready){abort_owner(0);(void)HAL_CAN_Stop(&mechanism_can2);}
  yaw_probe_seen=false;yaw_probe_waiting=false;step_seen=0;
  memset(status_waiting,0,sizeof status_waiting);memset(speed_waiting,0,sizeof speed_waiting);
  memset(pos_waiting,0,sizeof pos_waiting);memset(pos_sent,0,sizeof pos_sent);memset(zero_samples,0,sizeof zero_samples);
  diag_reset_tracking();
  can2_ready=init_can2();if(!can2_ready){can2_fault=true;return false;}
  can2_fault=false;
 }
 if(step_stopping)return false; /* Recovered bus must still prove the pending axes stopped. */
 for(unsigned i=0;i<2;i++)abort_owner(step_id[i]);
 memset(speed_waiting,0,sizeof speed_waiting);memset(speed_sent,0,sizeof speed_sent);
 memset(pos_waiting,0,sizeof pos_waiting);memset(pos_sent,0,sizeof pos_sent);
 diag_reset_tracking(); /* A successful reset invalidates all cached feedback. */
 port_fault=false;
 if(yaw.state==DM_FAULT||yaw.state==DM_DONE)return DM_Reset(&yaw);
 return true;
}
void MP_StopAll(void){
 uint8_t preparing=step_enabling;
 step_enabling=step_enable_sent=0;
 uint32_t now=HAL_GetTick();
 if(can2_ready&&DM_Active(&yaw))DM_Stop(&yaw,now);
 for(unsigned i=0;i<2;i++)if((step_moving|preparing)&(1u<<i))(void)MP_Output(0,i+1,0);
 for(unsigned i=0;i<3;i++)if(servo_started&(1u<<i))(void)MP_Output(0,i+3,0);
}
bool MP_EnableAxis(unsigned axis,uint32_t now){
 if(axis!=MR_LIFT&&axis!=MR_EXTEND)return false;
 unsigned i=axis-1u;
 if(!can2_ready||MP_Fault()||MP_Busy()||step_moving||!step_configured(i)||
  !(step_seen&(1u<<i))||(uint32_t)(now-step_at[i])>=300u||!AF_ZdtHealthy(step_health[i],step_status[i]|1u))return false;
 /* Enabled is not evidence of zero speed (e.g. after an MCU-only reset). */
 step_prepared&=(uint8_t)~(1u<<i);
 if(!MP_Output(0,axis,0))return false;
 step_enabling|=(uint8_t)(1u<<i);step_enable_sent&=(uint8_t)~(1u<<i);enable_started[i]=now;
 return true;
}
void MP_Service(uint32_t now){
 for(unsigned i=0;i<3;i++)if((servo_stopping&(1u<<i))&&(uint32_t)(now-servo_stop_at[i])>=100u){
  /* Commissioning requires verifying signal-loss stops this specific servo. */
  TIM4->CCER&=~(1u<<(4*i));GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_12<<i;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_PULLDOWN;HAL_GPIO_Init(GPIOD,&g);
  servo_stopping&=(uint8_t)~(1u<<i);servo_started&=(uint8_t)~(1u<<i);
 }
 if(!can2_ready)return;
 bool delayed=have_service&&(uint32_t)(now-last_service)>30u;
 have_service=true;last_service=now;
 if(delayed){
  step_seen=0;yaw_probe_seen=false;yaw_probe_waiting=false;
  memset(status_waiting,0,sizeof status_waiting);memset(speed_waiting,0,sizeof speed_waiting);
  memset(pos_waiting,0,sizeof pos_waiting);memset(pos_sent,0,sizeof pos_sent);
  diag_invalidate(); /* Pre-gap feedback must never look live. */
  if(step_moving||step_enabling||DM_Active(&yaw))can2_fault=true;
 }
 if((mechanism_can2.Instance->ESR&(CAN_ESR_BOFF|CAN_ESR_EPVF))||__HAL_CAN_GET_FLAG(&mechanism_can2,CAN_FLAG_FOV0))can2_fault=true;
 /* Snapshot completion bits before clearing W1C flags, including multiple completions. */
 collect_tx_completions();
 for(unsigned i=0;i<3;i++)if(pending[i]){
  if((uint32_t)(now-pending_at[i])>=20u){abort_owner(pending_owner[i]);can2_fault=true;}
 }
 uint8_t negative,positive;MP_Limits(&negative,&positive);
 if(DM_Active(&yaw)&&((yaw.command_velocity<0&&(negative&1u))||(yaw.command_velocity>0&&(positive&1u))))DM_Emergency(&yaw,DM_EMERGENCY,now);
 if(can2_fault){
  step_prepared=0;
  if(DM_Active(&yaw))DM_Emergency(&yaw,DM_TX_ERROR,now);
  MP_StopAll();
 }
 /* Dispatch before emitting new queries, so old queued frames cannot answer a new request. */
 for(unsigned i=0;i<8&&HAL_CAN_GetRxFifoFillLevel(&mechanism_can2,CAN_RX_FIFO0);i++){
  CAN_RxHeaderTypeDef h;CanFrame_t f={0};if(HAL_CAN_GetRxMessage(&mechanism_can2,CAN_RX_FIFO0,&h,f.data)!=HAL_OK){can2_fault=true;break;}
  if(can2_fault||delayed||h.RTR!=CAN_RTR_DATA||h.DLC>8)continue;
  f.id=h.IDE==CAN_ID_EXT?h.ExtId:h.StdId;f.ext=h.IDE==CAN_ID_EXT;f.dlc=(uint8_t)h.DLC;
  if(f.ext){step_receive(&f,now);}
  else if(yaw_configured()&&f.id==RC_YAW_MASTER_ID&&f.dlc==8){
   if(yaw_probe_waiting&&(uint32_t)(now-yaw_probe_tx)<100u&&f.data[0]==RC_YAW_CAN_ID&&f.data[1]==0&&f.data[2]==0x33&&f.data[3]==0x0a&&f.data[4]==1&&f.data[5]==0&&f.data[6]==0&&f.data[7]==0){yaw_probe_seen=true;yaw_probe_at=now;yaw_probe_waiting=false;}
   DM_Frame dm={.id=(uint16_t)f.id,.len=8};memcpy(dm.data,f.data,8);DM_OnFrame(&yaw,&dm,now);
  }
 }
 __HAL_CAN_CLEAR_FLAG(&mechanism_can2,CAN_FLAG_FOV0);
 if(parallel_monitor){
  for(unsigned i=0;i<2;i++)if((step_moving&(1u<<i))&&(uint32_t)(now-step_run_at[i])>=400u &&
   (!(diag_speed_valid&(1u<<i))||!(diag_pos_valid&(1u<<i))||
    (uint32_t)(now-diag_speed_at[i])>=300u||(uint32_t)(now-diag_pos_at[i])>=300u))port_fault=true;
 }
 if(port_fault){step_prepared=0;MP_StopAll();}
 DM_Poll(&yaw,now);
 if(parallel_monitor&&!can2_fault&&(!have_diag_query||(uint32_t)(now-diag_query_at)>=25u)){
  unsigned slot=diag_query_slot++%4u;
  (void)step_query(slot>>1u,(slot&1u)?0x36:0x35,now);
  diag_query_at=now;have_diag_query=true;
 }
 for(unsigned i=0;i<2;i++)if(step_stopping&(1u<<i)){
  if((uint32_t)(now-stop_started[i])>=500u)port_fault=true;
  if((uint32_t)(now-stop_retry[i])>=50u){
   stop_retry[i]=now;(void)step_stop(i);
   (void)step_query(i,0x35,now);
  }
 }
 for(unsigned i=0;i<2;i++)if(step_enabling&(1u<<i)){
  if((uint32_t)(now-enable_started[i])>=1500u){port_fault=true;MP_StopAll();break;}
  if(step_stopping&(1u<<i))continue;
  if(!(step_enable_sent&(1u<<i))){
   CanFrame_t f={.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=5,.data={0xf3,0xab,1,0,0x6b}};
   if(can2_send(&f,step_id[i],false)){
    step_enable_sent|=(uint8_t)(1u<<i);enable_written[i]=now;
    step_seen&=(uint8_t)~(1u<<i);status_waiting[i]=status_sent[i]=false;
   }
  }else if((step_seen&(1u<<i))&&(uint32_t)(step_at[i]-enable_written[i])<0x80000000u&&AF_ZdtHealthy(step_health[i],step_status[i])){
   step_prepared|=(uint8_t)(1u<<i);
   step_enabling&=(uint8_t)~(1u<<i);step_enable_sent&=(uint8_t)~(1u<<i);
  }
 }
 if(!can2_fault&&(uint32_t)(now-last_query)>=25u){
  unsigned i=(query_slot++)%2;last_query=now;
  if(step_addressed(i))(void)step_query(i,0x3c,now);
 }
 if(!can2_fault&&yaw_configured()&&!DM_Active(&yaw)&&yaw.state!=DM_FAULT&&(uint32_t)(now-yaw_probe_tx)>=200u&&HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)>1u){
  DM_Frame read={.id=0x7ff,.len=4,.data={RC_YAW_CAN_ID,0,0x33,0x0a}};
  if(yaw_send(0,&read)){yaw_probe_tx=now;yaw_probe_waiting=true;}
 }
}
static int32_t milli(float v){return (int32_t)(v*1000.0f);}
void MP_GetDiagnostics(MP_Diagnostics *d,uint32_t now){
 if(!d)return;
 memset(d,0,sizeof(*d));
 d->port_fault=port_fault?1u:0u;
 d->can2_fault=can2_fault?1u:0u;
 d->step_stopping=step_stopping;
 d->zero_samples[0]=zero_samples[0];d->zero_samples[1]=zero_samples[1];
 d->speed_valid=diag_speed_valid;d->pos_valid=diag_pos_valid;
 for(unsigned i=0;i<2;i++){
  d->speed_rpm10[i]=diag_speed_rpm10[i];
  d->speed_at[i]=diag_speed_at[i];
  d->pos_mag[i]=diag_pos_mag[i];
  d->pos_negative[i]=diag_pos_negative[i];
  d->pos_at[i]=diag_pos_at[i];
 }
 d->yaw_state=(uint8_t)yaw.state;d->yaw_fault=(uint8_t)yaw.fault;
 d->yaw_have_feedback=yaw.have_feedback?1u:0u;
 if(yaw.have_feedback){
  d->yaw_position_mrad=milli(yaw.feedback.position);
  d->yaw_velocity_mrad_s=milli(yaw.feedback.velocity);
  d->yaw_torque_mnm=milli(yaw.feedback.torque);
 }
 d->yaw_last_rx=yaw.last_rx;
 d->yaw_supply_uv_mv=isfinite(yaw.supply_uv)&&yaw.supply_uv>0&&yaw.supply_uv<1000?milli(yaw.supply_uv):-1;
 d->yaw_supply_mv=isfinite(yaw.supply_voltage)&&yaw.supply_voltage>0&&yaw.supply_voltage<1000?milli(yaw.supply_voltage):-1;
 d->yaw_parameter_register=yaw.parameter_register;
 d->yaw_parameter_bits=yaw.parameter_bits;d->yaw_parameter_at=yaw.parameter_at;
 /* One extra read-only query per call, rotating 0x35/0x36 per axis at >=25 ms.
  * Boot emits none; every query still leaves one mailbox free for motion/stop. */
 if(can2_ready&&!can2_fault&&(!have_diag_query||(uint32_t)(now-diag_query_at)>=25u)){
  unsigned slot=diag_query_slot++%4u;
  unsigned axis=slot>>1u;uint8_t command=(slot&1u)?0x36:0x35;
  if(step_addressed(axis))(void)step_query(axis,command,now);
  diag_query_at=now;have_diag_query=true;
 }
}

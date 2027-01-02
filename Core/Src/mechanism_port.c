#include "mechanism_port.h"
#include "mechanism_remote.h"
#include "board_CAN2_1M_X35_ID5_X28_ID6_DM4310_MANUAL_JOG.h"
#include "actuator_frames.h"
#include "x_step_tracker.h"
#include "x_step_observer.h"
#include "dm_j4310_yaw_guard.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>
#ifndef RC_EXTEND_HOST_TRACKING_ENABLED
#define RC_EXTEND_HOST_TRACKING_ENABLED 0
#endif
/* Sole CAN2 owner: standard DM frames and extended ZDT X frames share hardware. */
static CAN_HandleTypeDef mechanism_can2;
static DM_Controller yaw;
static bool yaw_read_waiting,yaw_read_cooling,yaw_read_valid;
static uint8_t yaw_read_reg;static uint32_t yaw_read_requested,yaw_read_raw,yaw_read_at;

_Static_assert(sizeof(MP_YawTraceEntry)==40,"Yaw trace RAM budget");
static MP_YawTraceEntry yaw_trace[MP_YAW_TRACE_CAPACITY];
static MP_YawTraceInfo yaw_trace_info;
static unsigned yaw_trace_head;
static uint32_t yaw_trace_trigger_total,yaw_trace_tx_at;
static uint8_t yaw_trace_tx[8];
static uint16_t yaw_trace_tx_id;
static bool yaw_trace_active,yaw_trace_tx_valid;
static int32_t yaw_micro(float value){return (int32_t)(value*1000000.0f);}
static void yaw_trace_begin(void){
 uint32_t session=yaw_trace_info.session+1u;
 memset(&yaw_trace_info,0,sizeof yaw_trace_info);yaw_trace_info.session=session;
 yaw_trace_info.trigger_index=65535;yaw_trace_head=0;yaw_trace_active=true;
 yaw_trace_tx_valid=false;yaw_trace_tx_at=0;memset(yaw_trace_tx,0,sizeof yaw_trace_tx);
}
static void yaw_trace_finish(void){
 if(yaw_trace_active&&(yaw.state==DM_DONE||yaw.state==DM_FAULT)){
  yaw_trace_active=false;yaw_trace_info.frozen=1;
  yaw_trace_info.reason=yaw.state==DM_DONE?MP_YAW_TRACE_DONE:MP_YAW_TRACE_FAULT;
 }
}
static void yaw_trace_feedback(const DM_Frame *f,uint32_t now){
 if(!yaw_trace_active||yaw.state==DM_IDLE||yaw.state==DM_PRECHECK)return;
 /* Mirror DM's parameter demultiplexing: these eight-byte replies are not
  * shaft feedback, even when they share its CAN ID. */
 if(DM_IsParameterReply(&yaw,f))return;
 DM_Feedback fb;
 if(!DM_DecodeFeedback(f,yaw.config.motor_id,yaw.config.master_id,yaw.limits,&fb))return;
 MP_YawTraceEntry *e=&yaw_trace[yaw_trace_head];memset(e,0,sizeof *e);
 e->at=now;e->tx_at=yaw_trace_tx_at;e->position_urad=yaw_micro(fb.position);
 e->velocity_urad_s=yaw_micro(fb.velocity);e->torque_unm=yaw_micro(fb.torque);
 if(abs(e->velocity_urad_s)>yaw_trace_info.peak_velocity_urad_s)
  yaw_trace_info.peak_velocity_urad_s=abs(e->velocity_urad_s);
 e->target_urad=yaw_micro(yaw.target_position);e->command_urad_s=yaw_micro(yaw.command_velocity);
 memcpy(e->tx,yaw_trace_tx,8);e->tx_valid=yaw_trace_tx_valid;e->status=fb.status;e->tx_id=yaw_trace_tx_id;
 yaw_trace_head=(yaw_trace_head+1u)%MP_YAW_TRACE_CAPACITY;
 if(yaw_trace_info.count<MP_YAW_TRACE_CAPACITY)yaw_trace_info.count++;
 yaw_trace_info.total++;
 if(!yaw_trace_info.triggered&&fabsf(fb.velocity)>DM_RAW_SPEED_LIMIT_RAD_S){
  yaw_trace_info.triggered=1;yaw_trace_info.trigger_at=now;
  yaw_trace_trigger_total=yaw_trace_info.total;yaw_trace_info.post_left=MP_YAW_TRACE_POST;
 }else if(yaw_trace_info.triggered&&yaw_trace_info.post_left&&!--yaw_trace_info.post_left){
  yaw_trace_active=false;yaw_trace_info.frozen=1;yaw_trace_info.reason=MP_YAW_TRACE_POST_DONE;
 }
}
static bool can2_ready,pwm_ready,port_fault,can2_fault;
static uint8_t can_fault_code,can_fault_owner,can_fault_command,step_stop_sent;static uint32_t can_fault_tick,can_fault_esr,can_fault_tsr,can_fault_age,last_priority_tx;static bool have_priority_tx;
static bool pending[3];static uint32_t pending_at[3];static uint8_t pending_owner[3],pending_command[3];
static uint8_t wheel_seen,step_seen,step_health[2],step_status[2];
static uint32_t wheel_at[4],step_at[2],last_query;
static uint16_t wheel_rpm[4];
static uint8_t step_moving,step_stopping,servo_started;
static uint32_t step_run_at[2];
static bool parallel_monitor;
static bool extend_open_verified,extend_x_verified;
static bool calibration_active,calibration_tx_complete,calibration_aborting,calibration_quiet;
static uint8_t calibration_state,calibration_ack;
static uint32_t calibration_started,calibration_quiet_since;
static uint8_t fault_reason,fault_axis;static int16_t fault_speed,fault_command;
static int16_t step_command_rpm10[2];
#if RC_COMPETITION_ARM
/* A falling command reaches the shaft later. Capture the pre-brake
 * speed once, never extend the allowance on subsequent ramp samples. */
static uint32_t decel_at[2];
static int decel_start[2];
static void note_step_command(unsigned i,int rpm10,uint32_t now){
 int prior=step_command_rpm10[i];
 if(!(step_moving&(1u<<i))||prior*rpm10<=0||abs(rpm10)>abs(prior)){
  decel_start[i]=0;
 }else if(abs(rpm10)<abs(prior)&&!decel_start[i]){
  decel_start[i]=abs(prior);
  decel_at[i]=now;
 }
}
#endif
static uint8_t step_reference_active;static float step_reference_error[2];
static XT_State extend_tracker;static XO_State extend_observer;
static uint8_t stationary_samples[2],pid_write_tx;static uint32_t stationary_at[2];
static uint8_t pid_axis,pid_next,pid_size;static bool pid_waiting,pid_sent,pid_valid;
static bool mode_waiting,mode_sent,mode_unverified;static uint8_t mode_ack,mode_opcode;static uint32_t mode_wanted,mode_at;
static uint8_t info_size;
static bool system_valid;static uint8_t system_axis,system_bytes[35];static uint32_t system_at;
static bool info_valid;static uint8_t info_axis,info_opcode,info_bytes[5];static uint32_t info_at;
static uint8_t pid_reject;static uint32_t pid_proof_until;
static bool pid_unverified;static uint8_t pid_expected_ki;static uint32_t pid_expected_vkp;
static bool pid_write_waiting,pid_write_ack;static uint32_t pid_write_at;
static uint32_t pid_requested,pid_at,pid_values[4];static uint8_t pid_bytes[35],pid_opcode;static bool config_valid;static uint8_t config_axis,config_bytes[35];static uint32_t config_at;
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
static bool current_waiting,current_sent,current_seen;
static uint32_t current_request,current_at;
static uint16_t current_ma;
static uint32_t status_request[2],speed_request[2],pos_request[2];
/* Passive SWD diagnostics since boot. tx_ok counts completed 3C queries,
   rx any addressed extended data, valid matched fresh 3C responses.
   CAN ACK alone does not identify a responding motor. No control use. */
static volatile struct {uint32_t tx_ok,rx,valid;} step_diag[2];
/* Record the last wire image even when its packet layout is not recognized.
   Fixed-size, foreground-only, no change to filters, queries or permissives. */
typedef struct {
 uint32_t count,at;
 uint8_t part,dlc,data[8];
} StepWire;
static volatile StepWire step_wire[2][7];
static void observe_step(unsigned axis,uint32_t id,unsigned dlc,const uint8_t *data,uint32_t now){
 static const uint8_t code[]={0x3c,0x35,0x36,0x27,0x1a,0x31};
 unsigned k=0;
 while(k<sizeof code && (!dlc || code[k]!=data[0]))k++;
 volatile StepWire *s=&step_wire[axis][k];
 s->part=(uint8_t)id;s->dlc=(uint8_t)dlc;
 for(unsigned i=0;i<8;i++)s->data[i]=i<dlc?data[i]:0;
 s->at=now;s->count++;step_diag[axis].rx++;
}
static uint8_t diag_speed_valid,diag_pos_valid;
static uint32_t moving_samples;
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
static int step_max(unsigned i){
#if RC_COMPETITION_ARM
 return i?RC_EXTEND_SPEED_LIMIT_RPM10:RC_LIFT_SPEED_LIMIT_RPM10;
#else
 (void)i;return RC_AXIS_SPEED_LIMIT_RPM10;
#endif
}
static unsigned step_accel(unsigned i){
#if RC_COMPETITION_ARM
 return i?RC_EXTEND_ACCEL_RPM_S:RC_LIFT_ACCEL_RPM_S;
#else
 (void)i;return RC_AXIS_ACCEL_RPM_S;
#endif
}
static bool step_configured(unsigned i){
 bool verified_limits=(i==0?RC_LIFT_LIMITS_DIRECTION_AND_LOAD_VERIFIED:RC_EXTEND_LIMITS_DIRECTION_AND_LOAD_VERIFIED) && limits_valid(i+1);
 return step_addressed(i) && (verified_limits||manual_without_external_limits(i+1)) &&
 (step_sign[i]==1||step_sign[i]==-1) && step_max(i)>0 && step_max(i)<=(RC_COMPETITION_ARM?(i?800:2400):100);
}
static bool yaw_configured(void){return (RC_YAW_24V_WIRING_AND_ENVELOPE_VERIFIED && limits_valid(MR_YAW))||manual_without_external_limits(MR_YAW);}
/* Independent of enable/stop proof: two solicited, separated, recent
 * samples in the same idle interval. Never used to create a preparation. */
static uint8_t parked_speed,parked_position;
static uint32_t parked_speed_at[2],parked_position_at[2];
static void diag_invalidate(void){
 parked_speed=parked_position=0;
 XO_Reset(&extend_observer);
 current_seen=current_waiting=current_sent=false;
 current_request=current_at=current_ma=0;
 diag_speed_valid=diag_pos_valid=0;moving_samples=0;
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
static void can_fault(unsigned code){
 if(!can2_fault){can_fault_code=(uint8_t)code;can_fault_tick=HAL_GetTick();can_fault_esr=mechanism_can2.Instance->ESR;can_fault_tsr=mechanism_can2.Instance->TSR;}
 can2_fault=true;
}
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
#include "lift_trace.h"
static void lt_tx(unsigned axis,uint8_t command);
static bool lt_free(uint32_t now);
static void lt_mark(uint32_t now);
static bool lt_is_chassis(void);
#endif
static void collect_tx_completions(void){
 uint32_t snapshot=mechanism_can2.Instance->TSR,clear=0;
 for(unsigned i=0;i<3;i++){
  uint32_t done=CAN_TSR_RQCP0<<(8*i),ok=CAN_TSR_TXOK0<<(8*i);
  if(!(snapshot&done))continue;
  clear|=done;
  if(pending[i]){
   pending[i]=false;if(!(snapshot&ok))can_fault(5);
   else for(unsigned a=0;a<2;a++)if(pending_owner[i]==step_id[a]){
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
    lt_tx(a,pending_command[i]);
#endif
    if(pending_command[i]==0x3c){status_sent[a]=true;step_diag[a].tx_ok++;}
    if(pending_command[i]==0x35)speed_sent[a]=true;
    if(pending_command[i]==0x36)pos_sent[a]=true;
    if(a==1 && pending_command[i]==0x27 && current_waiting)current_sent=true;
    if(a==1 && pending_command[i]==6 && calibration_active)calibration_tx_complete=true;
    if(a==1 && pending_command[i]==mode_opcode && mode_waiting)mode_sent=true;
    if(pid_waiting&&pending_command[i]==pid_opcode&&pid_axis==a+1u)pid_sent=true;
    if(pending_command[i]==0x4a&&pid_write_waiting&&a==1u&&pid_write_tx<3)pid_write_tx++;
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
   if(a==1 && pending_command[i]==0x27)current_waiting=current_sent=false;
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
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
 lt_mark(HAL_GetTick());
#endif
 if(stop){last_priority_tx=HAL_GetTick();have_priority_tx=true;}
 for(unsigned i=0;i<3;i++)if(box==(1u<<i)){pending[i]=true;pending_owner[i]=owner;pending_command[i]=f->data[0];pending_at[i]=HAL_GetTick();}
 return true;
}
static bool yaw_send(void *context,const DM_Frame *f){
 (void)context;
 if(!yaw_configured()||!f||f->id>0x7ff||(f->len!=4&&f->len!=8))return false;
 bool stop=f->len==8 && f->data[7]==0xfd;
 for(unsigned i=0;i<7 && stop;i++)stop=f->data[i]==0xff;
 CanFrame_t frame={.id=f->id,.dlc=f->len};memcpy(frame.data,f->data,f->len);
 bool sent=can2_send(&frame,1,stop);
 if(sent&&yaw_trace_active&&f->id==DM_ControlId(yaw.config.motor_id,DM_NATIVE_MODE)&&f->len==(RC_YAW_NATIVE_SPEED_SERVO?4:8)){
  bool special=true;for(unsigned i=0;i<7;i++)if(f->data[i]!=0xff)special=false;
  if(!special){memset(yaw_trace_tx,0,8);memcpy(yaw_trace_tx,f->data,f->len);yaw_trace_tx_at=HAL_GetTick();yaw_trace_tx_valid=true;yaw_trace_tx_id=f->id;}
 }
 return sent;
}
static bool step_stop(unsigned i){
 CanFrame_t f={.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=4,.data={0xfe,0x98,0,0x6b}};
 bool sent=can2_send(&f,step_id[i],true);if(sent)step_stop_sent|=(uint8_t)(1u<<i);return sent;
}
static bool step_query(unsigned i,uint8_t command,uint32_t now){
 /* Leave one hardware mailbox available for motion/stop commands. */
 if(!can2_ready||HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)<=1u)return false;
 bool *waiting;uint32_t *requested;
 if(command==0x3c){waiting=&status_waiting[i];requested=&status_request[i];}
 else if(command==0x36){waiting=&pos_waiting[i];requested=&pos_request[i];}
 else if(command==0x35){waiting=&speed_waiting[i];requested=&speed_request[i];}
 else if(command==0x27 && i==1){waiting=&current_waiting;requested=&current_request;}
 else return false;
 if(*waiting&&(uint32_t)(now-*requested)<100u)return false;
 CanFrame_t f={.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=2,.data={command,0x6b}};
 if(!can2_send(&f,step_id[i],false))return false;
 if(command==0x3c)status_sent[i]=false;
 else if(command==0x36)pos_sent[i]=false;
 else if(command==0x27)current_sent=false;
 else speed_sent[i]=false;
 *waiting=true;*requested=now;return true;
}
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
/* Reorder (never add) one diagnostic slot when a queued reversal can take
 * its next stop sample. Give each threshold just one early query. A missing
 * or nonzero reply returns to the fair sweep, with normal timeout handling.
 * The RX gate still requires two distinct, confirmed replies at 100/+40 ms. */
static bool due_stop_query(uint32_t now){
 if(!parallel_monitor || !step_stopping)return false;
 for(unsigned i=0;i<2;i++){
  if(!(step_stopping&step_stop_sent&(1u<<i)))continue;
  uint32_t due=zero_samples[i]?zero_at[i]+40u:stop_started[i]+100u;
  if((uint32_t)(now-due)>=0x80000000u ||
     (uint32_t)(speed_request[i]-due)<0x80000000u ||
     (uint32_t)(now-speed_request[i])<20u)continue;
  if(step_query(i,0x35,now))return true;
 }
 return false;
}
#endif
static bool init_can2(void){
 if(!RC_CAN2_PB13_PB12_CONFIRMED || (RC_CAN2_COMMON_BITRATE!=500000u&&RC_CAN2_COMMON_BITRATE!=1000000u) || HAL_RCC_GetPCLK1Freq()!=42000000u)return false;
 __HAL_RCC_GPIOB_CLK_ENABLE();__HAL_RCC_CAN1_CLK_ENABLE();__HAL_RCC_CAN2_CLK_ENABLE();
 GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_12|GPIO_PIN_13;g.Mode=GPIO_MODE_AF_PP;g.Speed=GPIO_SPEED_FREQ_VERY_HIGH;g.Alternate=GPIO_AF9_CAN2;HAL_GPIO_Init(GPIOB,&g);
 memset(&mechanism_can2,0,sizeof mechanism_can2);
 /* 42 MHz / 3 / 14 = 1 Mbps. Sample at 11/14 on CAN2 to avoid the
  * form errors seen polling ID6 at 12/14. Keep the 500 kbps timing. */
 const bool fast=RC_CAN2_COMMON_BITRATE==1000000u;
 mechanism_can2.Instance=CAN2;
 mechanism_can2.Init.Prescaler=fast?3u:6u;
 mechanism_can2.Init.Mode=CAN_MODE_NORMAL;
 mechanism_can2.Init.SyncJumpWidth=fast?CAN_SJW_2TQ:CAN_SJW_1TQ;
 mechanism_can2.Init.TimeSeg1=fast?CAN_BS1_10TQ:CAN_BS1_11TQ;
 mechanism_can2.Init.TimeSeg2=fast?CAN_BS2_3TQ:CAN_BS2_2TQ;
 mechanism_can2.Init.ReceiveFifoLocked=ENABLE;mechanism_can2.Init.TransmitFifoPriority=ENABLE;
 mechanism_can2.Init.AutoRetransmission=ENABLE; /* NART=0; CAN1 does the same. */
 if(HAL_CAN_Init(&mechanism_can2)!=HAL_OK)return false;
 CAN_FilterTypeDef f={0};f.FilterBank=14;f.SlaveStartFilterBank=14;f.FilterMode=CAN_FILTERMODE_IDMASK;f.FilterScale=CAN_FILTERSCALE_32BIT;
 f.FilterIdHigh=RC_YAW_MASTER_ID<<5;f.FilterMaskIdHigh=0xffe0;f.FilterMaskIdLow=6;f.FilterFIFOAssignment=CAN_FILTER_FIFO0;f.FilterActivation=ENABLE;
 if(HAL_CAN_ConfigFilter(&mechanism_can2,&f)!=HAL_OK)return false;
 for(unsigned i=0;i<2;i++){
  uint32_t bits=((uint32_t)step_id[i]<<11)|4u; /* (extended ID << 3) | IDE */
  f.FilterBank=15u+i;f.FilterIdHigh=bits>>16;f.FilterIdLow=bits&0xffffu;
  f.FilterMaskIdHigh=0xffffu;f.FilterMaskIdLow=0xf806u; /* exact motor address, any fragment; IDE/RTR checked */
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
 memset(&yaw_trace_info,0,sizeof yaw_trace_info);yaw_trace_info.trigger_index=65535;
 yaw_trace_active=yaw_trace_tx_valid=false;yaw_trace_head=0;
 yaw_read_waiting=yaw_read_cooling=yaw_read_valid=false;
 diag_reset_tracking();
 memset(pos_waiting,0,sizeof pos_waiting);memset(pos_sent,0,sizeof pos_sent);memset(pos_request,0,sizeof pos_request);
 DM_Config c={RC_YAW_CAN_ID,RC_YAW_MASTER_ID,0.1f,10.0f,1.0f,0.10f,RC_YAW_24V_VARIANT_CONFIRMED!=0};DM_Init(&yaw,c,yaw_send,0);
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
 if(calibration_active||mode_waiting||mode_unverified||port_fault||can2_fault||pid_write_waiting||pid_unverified)return 0;
 bool bus_ok=can2_ready && !(mechanism_can2.Instance->ESR&(CAN_ESR_BOFF|CAN_ESR_EPVF));
 uint8_t mask=bus_ok && yaw_configured() && yaw.state!=DM_FAULT &&
  (DM_Active(&yaw)||(yaw_probe_seen&&(uint32_t)(now-yaw_probe_at)<500u)) ? 1u:0u;
 for(unsigned i=0;i<2;i++)if(bus_ok&&!(step_stopping&(1u<<i))&&!(step_enabling&(1u<<i))&&step_configured(i)&&(step_prepared&(1u<<i))&&(step_seen&(1u<<i))&&(uint32_t)(now-step_at[i])<300u &&
   AF_ZdtHealthy(step_health[i],step_status[i])&&
   (i!=1||!RC_EXTEND_HOST_TRACKING_ENABLED||(extend_open_verified&&extend_x_verified&&
    (diag_pos_valid&2u)&&(diag_speed_valid&2u)&&(uint32_t)(now-diag_pos_at[1])<300u&&
    (uint32_t)(now-diag_speed_at[1])<300u)))mask|=(uint8_t)(1u<<(i+1));
 for(unsigned i=0;i<3;i++)if(pwm_ready&&servo_kind[i]==1&&neutral[i]>=1000&&neutral[i]<=2000&&limits_valid(i+3))mask|=(uint8_t)(1u<<(i+3));
 return mask;
}
static MP_ChassisIssue chassis_issue;
MP_ChassisIssue MP_LastChassisIssue(void){return chassis_issue;}
static bool chassis_reject(const char *why,unsigned id,uint32_t now){
 chassis_issue=(MP_ChassisIssue){why,id,id?wheel_rpm[id-1]:0,id?now-wheel_at[id-1]:0};
 return false;
}
static bool chassis_check(uint32_t now,bool linked){
 if(!CanBridge_IsOpen())return chassis_reject("CLOSED",0,now);
 uint8_t timeout=linked?CanBridge_WheelTimeoutMask():0;
 uint8_t allowed=linked?(CanBridge_RecentWheelMask(now)|CanBridge_BrakingWheelMask(now)):0;
 for(unsigned i=0;i<4;i++){
  unsigned id=i+1;
  if(timeout&(1u<<id))return chassis_reject("TIMEOUT",id,now);
  if(!(wheel_seen&(1u<<i)))return chassis_reject("MISSING",id,now);
  if((uint32_t)(now-wheel_at[i])>=300u)return chassis_reject("STALE",id,now);
  if(wheel_rpm[i]&&!(allowed&(1u<<id)))return chassis_reject("MOTION",id,now);
 }
 return !timeout||chassis_reject("TIMEOUT",0,now);
}
bool MP_ChassisLinked(uint32_t now){
 /* Even a stale staged point must never become a linked speed intent. */
 if(yaw.point_pending||yaw.trial_pending_ms)return chassis_reject("POINT",0,now);
 return chassis_check(now,true);
}
bool MP_ChassisStill(uint32_t now){return chassis_check(now,false);}
bool MP_ChassisStoppedSince(uint32_t now,uint32_t since){
 if(!MP_ChassisStill(now))return false;
 for(unsigned i=0;i<4;i++)if((uint32_t)(wheel_at[i]-since)>=0x80000000u)return false;
 return true;
}
/* X open-loop electrical drive, with main-controller encoder trajectory tracking. */
static bool step_reference(unsigned i,int *rpm10,uint32_t now){
 if(i!=1||(!parallel_monitor&&!RC_EXTEND_HOST_TRACKING_ENABLED))return true;
 if(!(step_reference_active&2u))XT_Reset(&extend_tracker);
 XT_Sample sample={
  .position_valid=(diag_pos_valid&2u)!=0,.speed_valid=(diag_speed_valid&2u)!=0,
  .position_negative=diag_pos_negative[1]!=0,.position_mag=diag_pos_mag[1],
  .position_at=diag_pos_at[1],.speed_at=diag_pos_at[1],
  .speed_rpm10=extend_observer.valid?extend_observer.rpm10:0
 };
 int16_t output=0;
 XT_Result result=XT_Update(&extend_tracker,&sample,step_sign[1],(int16_t)*rpm10,
                             step_max(i),now,&output);
 step_reference_error[1]=extend_tracker.error_deg;
 if(result!=XT_OK){
  step_reference_active&=(uint8_t)~2u;
  if(result!=XT_WAIT_FEEDBACK){
   fault_reason=result==XT_TRACKING_ERROR?2:3;fault_axis=MR_EXTEND;
   fault_speed=diag_speed_rpm10[1];fault_command=(int16_t)*rpm10;port_fault=true;
  }
  return false;
 }
 step_reference_active|=2u;*rpm10=output;return true;
}
static bool jog_lease,jog_precheck_cancelled;
void MP_SetJogLease(bool allow,uint32_t now){
 jog_lease=allow&&parallel_monitor;
 if(jog_lease)DM_RenewJogHold(&yaw,now);else jog_precheck_cancelled=false;
}
bool MP_JogHolding(void){return yaw.jog_hold&&yaw.state==DM_HOLDING;}
bool MP_Output(void *context,unsigned axis,int16_t effort){
 (void)context;if(axis>=6)return false;
 uint32_t now=HAL_GetTick();uint8_t neg,pos;MP_Limits(&neg,&pos);
 if(effort && (!(MP_ReadyMask(now)&(1u<<axis)) || (effort<0 && (neg&(1u<<axis))) || (effort>0 && (pos&(1u<<axis)))))return false;
 if(axis==MR_YAW){
  if(!can2_ready||!yaw_configured())return effort==0;
  if(!effort&&yaw.manual&&yaw.state>=DM_PRECHECK&&yaw.state<=DM_WAIT_ENABLED){
   bool cancelled=DM_CancelManual(&yaw,now);
   jog_precheck_cancelled=jog_lease&&cancelled;
   return cancelled;
  }
  bool new_session=effort&&(yaw.state==DM_IDLE||yaw.state==DM_DONE);
  float v=(float)effort*0.0001f;
  bool accepted;
  if(!effort&&jog_lease)accepted=DM_ReleaseJog(&yaw,now);
  else if(new_session&&jog_lease&&jog_precheck_cancelled)accepted=DM_RetryLinkedJog(&yaw,v,now);
  else accepted=DM_ManualJog(&yaw,v,now);
  if(new_session)jog_precheck_cancelled=false;
  if(accepted&&new_session&&yaw.state==DM_PRECHECK)yaw_trace_begin();
  yaw_trace_finish();return accepted;
 }
 if(axis==MR_LIFT||axis==MR_EXTEND){
  unsigned i=axis-1;if(!step_configured(i))return effort==0;
  if(!effort){
   step_reference_active&=(uint8_t)~(1u<<i);if(i==1)XT_Reset(&extend_tracker);
   if(!(step_stopping&(1u<<i))){step_stop_sent&=(uint8_t)~(1u<<i);stop_started[i]=now;zero_samples[i]=0;speed_waiting[i]=false;step_stopping|=(uint8_t)(1u<<i);}
   step_moving&=(uint8_t)~(1u<<i);
   if((step_stop_sent&(1u<<i))&&(uint32_t)(now-stop_retry[i])<50u)return true;
   stop_retry[i]=now;return step_stop(i);
  }
  if(effort < -1000 || effort > 1000)return false;
  int rpm10=(int)effort*step_max(i)/1000;
  if(!rpm10)rpm10=effort<0?-1:1;
  if(!step_reference(i,&rpm10,now))return false;
  CanFrame_t f={.id=(uint32_t)step_id[i]<<8,.ext=1,.dlc=8};
  if(!AF_ZdtXSpeed((int16_t)(rpm10*step_sign[i]),step_accel(i),f.data))return false;
  bool sent=can2_send(&f,step_id[i],false);
  if(sent){
#if RC_COMPETITION_ARM
   note_step_command(i,rpm10,now);
#endif
   if(!(step_moving&(1u<<i)))step_run_at[i]=now;
   step_moving|=(uint8_t)(1u<<i);
   step_command_rpm10[i]=(int16_t)rpm10;
  }
  return sent;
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
 if(id>=1&&id<=4&&f->dlc==5&&f->data[0]==0x35&&f->data[1]<=1){unsigned i=id-1;wheel_seen|=(uint8_t)(1u<<i);wheel_at[i]=now;wheel_rpm[i]=(uint16_t)((f->data[2]<<8)|f->data[3]);
  CanBridge_ObserveWheelSpeed(id,wheel_rpm[i],f->data[1]!=0,now);
 }
}
bool MP_StartCalibration(uint32_t now){
 if(calibration_state||MP_Busy()||MP_Fault()||step_moving||servo_started||!MP_ChassisStill(now))return false;
 if(diag_speed_valid!=3||diag_speed_rpm10[0]||diag_speed_rpm10[1]||
    (uint32_t)(now-diag_speed_at[0])>=200u||(uint32_t)(now-diag_speed_at[1])>=200u||
    stationary_samples[0]<2||stationary_samples[1]<2)return false;
 if(!(step_seen&2u)||(uint32_t)(now-step_at[1])>=200u||
    (step_health[1]&0x3fu)!=3u||(step_status[1]&0x0cu))return false;
 if(yaw.state!=DM_DONE||!yaw.have_feedback||yaw.feedback.status||
    fabsf(yaw.feedback.velocity)>=.05f||(uint32_t)(now-yaw.last_rx)>=300u)return false;
 collect_tx_completions();
 if(HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)!=3u)return false;
 CanFrame_t frame={.id=(uint32_t)step_id[1]<<8,.ext=1,.dlc=3,.data={6,0x45,0x6b}};
 if(!can2_send(&frame,step_id[1],false))return false;
 calibration_state=1;calibration_active=true;calibration_started=now;
 calibration_tx_complete=calibration_aborting=calibration_quiet=false;calibration_ack=0;
 step_prepared=0;stationary_samples[1]=0;diag_speed_valid&=(uint8_t)~2u;
 step_seen&=(uint8_t)~2u;status_waiting[1]=status_sent[1]=speed_waiting[1]=speed_sent[1]=false;
 return true;
}
void MP_GetCalibration(MP_CalibrationStatus *d,uint32_t now){
 if(!d)return;
 memset(d,0,sizeof *d);
 d->state=calibration_state;d->active=calibration_active;d->tx_complete=calibration_tx_complete;d->ack=calibration_ack;
 d->health_flags=step_health[1];d->zero_samples=stationary_samples[1];d->speed_rpm10=diag_speed_rpm10[1];
 d->health_at=step_at[1];d->speed_at=diag_speed_at[1];
 d->elapsed_ms=calibration_state?now-calibration_started:0;
 d->quiet_ms=calibration_quiet?now-calibration_quiet_since:0;
}
bool MP_VerifyYawStopped(uint32_t now){
 if(yaw_read_waiting||yaw_read_cooling||calibration_active||mode_waiting||pid_waiting||pid_write_waiting||DM_Active(&yaw)||step_stopping||step_enabling||servo_stopping||step_moving||MP_Fault()||!MP_ChassisStill(now))return false;
 return DM_Prepare(&yaw,now);
}
bool MP_QueryYawReadback(uint8_t reg,uint32_t now){
 bool allowed=reg==4||reg==5||reg==6||reg==0x0a||reg==0x19||reg==0x1a||reg==0x1b||reg==0x1c||reg==0x1f||reg==0x20||reg==0x3c;
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
 if(!allowed||MP_Busy()||MP_Fault()||step_moving||servo_started||!MP_ChassisStill(now))return false;
 bool stopped=yaw.state==DM_DONE&&yaw.have_feedback&&!yaw.feedback.status&&
    fabsf(yaw.feedback.velocity)<.01f&&(uint32_t)(now-yaw.last_rx)<300u;
 /* Before the first UQ0 there is only a mode probe, not a position proof.
  * Permit ONE read-only register here. This is not a preparation, does not
  * advance the DM machine and cannot count as a valid stopped sample. */
 bool cold_voltage=reg==0x3c&&yaw.state==DM_IDLE&&!yaw.armed&&!yaw.have_feedback&&
    !parallel_monitor&&yaw_probe_seen&&(uint32_t)(now-yaw_probe_at)<500u;
 if(!stopped&&!cold_voltage)return false;
#else
 if(!allowed||MP_Busy()||MP_Fault()||step_moving||servo_started||!MP_ChassisStill(now)||
    yaw.state!=DM_DONE||!yaw.have_feedback||yaw.feedback.status||fabsf(yaw.feedback.velocity)>=.01f||
    (uint32_t)(now-yaw.last_rx)>=300u)return false;
#endif
 DM_Frame query={.id=0x7ff,.len=4,.data={RC_YAW_CAN_ID,0,0x33,reg}};
 if(!yaw_send(0,&query))return false;
 yaw_read_reg=reg;yaw_read_requested=now;yaw_read_waiting=yaw_read_cooling=true;yaw_read_valid=false;return true;
}
bool MP_GetYawReadback(uint8_t *reg,uint32_t *raw,uint32_t *at,uint32_t now){
 if(!reg||!raw||!at)return false;
 *reg=yaw_read_reg;*raw=yaw_read_raw;*at=yaw_read_at;
 return yaw_read_valid&&(uint32_t)(now-yaw_read_at)<1000u;
}
uint32_t MP_YawRequiredTrialRun(void){return DM_HIGH_SPEED_ENABLED?DM_HIGH_TRIAL_RUN_MS:0;}
uint8_t MP_YawControlMode(void){return DM_NATIVE_MODE;}
uint32_t MP_YawTrialLimit(void){return DM_TRIAL_ENABLE_MS;}
uint32_t MP_YawTrialPendingMs(uint32_t now){
 if(MP_Busy()||MP_Fault()||yaw.state!=DM_DONE||yaw.armed||!yaw.prepared||!yaw.mode_verified||yaw.mode_uncertain||yaw.mode!=DM_NATIVE_MODE||
    !yaw.have_feedback||yaw.feedback.status||fabsf(yaw.feedback.velocity)>=.01f||(uint32_t)(now-yaw.last_rx)>=300u)return 0;
 return DM_TrialIntentValid(&yaw,yaw.trial_pending_ms)?yaw.trial_pending_ms:0;
}
bool MP_YawTrialIntentValid(uint32_t run_ms){
 return DM_TrialIntentValid(&yaw,run_ms);
}
static bool yaw_trial_stage_allowed(uint32_t now){
 if(MP_Busy()||MP_Fault()||step_moving||servo_started||!MP_ChassisStill(now))return false;
 if(diag_speed_valid!=3||diag_speed_rpm10[0]||diag_speed_rpm10[1]||
    stationary_samples[0]<2||stationary_samples[1]<2||
    (uint32_t)(now-diag_speed_at[0])>=200u||(uint32_t)(now-diag_speed_at[1])>=200u)return false;
 return true;
}
bool MP_SetYawTrial(uint32_t run_ms,uint32_t now){return yaw_trial_stage_allowed(now)&&DM_SetManualTrial(&yaw,run_ms,now);}
bool MP_SetYawPointTrial(float delta,uint32_t now){return yaw_trial_stage_allowed(now)&&DM_SetPointTrial(&yaw,delta,now);}
bool MP_SetYawPointHold(float delta,uint32_t now){return yaw_trial_stage_allowed(now)&&DM_SetPointHold(&yaw,delta,now);}
static bool extend_settings_allowed(bool require_encoder,uint32_t now){
 if(calibration_active||mode_waiting||pid_waiting||pid_write_waiting||pid_unverified||
    DM_Active(&yaw)||step_moving||step_stopping||step_enabling||servo_started||MP_Fault()||!MP_ChassisStill(now))return false;
 if(!config_valid||config_axis!=2||config_bytes[3]>1)return false;
 if(diag_speed_valid!=3||diag_speed_rpm10[0]||diag_speed_rpm10[1]||
    stationary_samples[0]<2||stationary_samples[1]<2||
    (uint32_t)(now-diag_speed_at[0])>=200u||(uint32_t)(now-diag_speed_at[1])>=200u)return false;
 if(!(step_seen&2u)||(uint32_t)(now-step_at[1])>=200u||(step_health[1]&0x3cu)||(step_status[1]&0x0cu))return false;
 if(require_encoder&&(step_health[1]&0x3fu)!=3u)return false;
 if(yaw.state!=DM_DONE||!yaw.have_feedback||yaw.feedback.status||
    fabsf(yaw.feedback.velocity)>=.05f||(uint32_t)(now-yaw.last_rx)>=300u)return false;
 collect_tx_completions();
 if(HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)!=3u)return false;
 return true;
}
/* Unloaded diagnostic only. Never persists mode or accepts arbitrary payloads. */
bool MP_SetExtendMode(bool closed,uint32_t now){
 if((mode_unverified&&mode_opcode!=0x46)||!extend_settings_allowed(!closed,now))return false;
 CanFrame_t f={.id=(uint32_t)step_id[1]<<8,.ext=1,.dlc=5,.data={0x46,0x69,0,closed?1:0,0x6b}};
 if(!can2_send(&f,step_id[1],false))return false;
 mode_at=now;mode_opcode=0x46;mode_wanted=closed?1u:0u;mode_waiting=mode_unverified=true;
 mode_sent=false;mode_ack=0;step_prepared&=(uint8_t)~2u;config_valid=false;extend_open_verified=false;
 return true;
}
unsigned MP_GetModeWriteState(void){
 if(mode_waiting)return 1;
 if(mode_unverified)return mode_ack==2?2:3;
 return 0;
}
bool MP_SetExtendRigidity(uint16_t coefficient,uint32_t now){
 /* Two exact RAM presets, with original readback required; no raw write path. */
 if((coefficient!=388u&&coefficient!=1560u)||!extend_settings_allowed(true,now)||
    (mode_unverified&&mode_opcode!=0x4b)||config_bytes[3]!=1||!info_valid||info_axis!=2||info_opcode!=0x23||info_size!=5)return false;
 uint32_t previous=((uint32_t)info_bytes[0]<<24)|((uint32_t)info_bytes[1]<<16)|
                   ((uint32_t)info_bytes[2]<<8)|info_bytes[3];
 if(previous!=388u&&previous!=1560u)return false;
 CanFrame_t f={.id=(uint32_t)step_id[1]<<8,.ext=1,.dlc=8,
               .data={0x4b,0x57,0,0,0,(uint8_t)(coefficient>>8),(uint8_t)coefficient,0x6b}};
 if(!can2_send(&f,step_id[1],false))return false;
 mode_at=now;mode_opcode=0x4b;mode_wanted=coefficient;mode_waiting=mode_unverified=true;
 mode_sent=false;mode_ack=0;step_prepared=0;info_valid=false;
 return true;
}
bool MP_SetExtendKi(uint8_t preset,uint32_t now){
 uint8_t ki=preset==128?0:(preset==127?18:(preset==126?36:preset));
 uint32_t vkp=(preset==126||preset==127)?12600:9600;
 pid_reject=1;
 if(calibration_active||mode_waiting||mode_unverified||(ki!=18&&ki!=36&&preset!=128)||pid_write_waiting||!pid_valid||pid_axis!=2||
  pid_values[0]!=126640||pid_values[1]!=126640||(pid_values[2]!=9600&&pid_values[2]!=12600)||
  (pid_values[3]!=0&&pid_values[3]!=18&&pid_values[3]!=36))return false;
 pid_reject=2;if(DM_Active(&yaw)||step_stopping||step_enabling||servo_stopping||step_moving||MP_Fault())return false;
 pid_reject=3;if(!MP_ChassisStill(now))return false;
 pid_reject=4;if(stationary_samples[0]<2||stationary_samples[1]<2)return false;
 pid_reject=5;if(!yaw.have_feedback||yaw.feedback.status!=0||fabsf(yaw.feedback.velocity)>=.05f||(uint32_t)(now-yaw.last_rx)>=300u)return false;
 pid_reject=6;if(!(diag_speed_valid&1u)||diag_speed_rpm10[0]!=0||(uint32_t)(now-diag_speed_at[0])>=300u)return false;
 pid_reject=7;if(!(diag_speed_valid&2u)||diag_speed_rpm10[1]!=0||(uint32_t)(now-diag_speed_at[1])>=300u)return false;
 pid_reject=8;collect_tx_completions();if(HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)!=3u)return false;
 pid_reject=0;
 uint8_t bytes[19]={0xc3,0};
 for(unsigned i=0;i<4;i++){
  uint32_t value=i==3?ki:(i==2?vkp:pid_values[i]);
  for(unsigned j=0;j<4;j++)bytes[2+4*i+j]=(uint8_t)(value>>(24-8*j));
 }
 bytes[18]=0x6b;pid_write_tx=0;pid_write_ack=false;pid_write_at=now;pid_write_waiting=true;pid_valid=false;pid_unverified=true;pid_expected_ki=ki;pid_expected_vkp=vkp;
 for(unsigned packet=0;packet<3;packet++){
  CanFrame_t f={.id=((uint32_t)step_id[1]<<8)|packet,.ext=1,.dlc=packet<2?8:6,.data={0x4a}};
  memcpy(f.data+1,bytes+7*packet,f.dlc-1);
  if(!can2_send(&f,step_id[1],false)){pid_write_waiting=false;port_fault=true;return false;}
 }
 pid_valid=false;return true;
}
unsigned MP_GetPidReject(void){return pid_reject;}
bool MP_GetPidWriteAck(void){return pid_write_ack;}
static bool query_settings(unsigned axis,uint32_t now,uint8_t opcode){
 if(calibration_active||mode_waiting||axis<1||axis>2||pid_write_waiting||DM_Active(&yaw)||step_stopping||step_enabling||servo_stopping||step_moving||MP_Fault()||!MP_ChassisStill(now))return false;
 if(pid_waiting&&(uint32_t)(now-pid_requested)<500u)return false;
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
 if(MP_LiftTraceInfo()->active||(opcode==0x43&&lt_is_chassis()&&!lt_free(now)))return false;
#endif
 CanFrame_t f={.id=(uint32_t)step_id[axis-1]<<8,.ext=1,.dlc=(opcode==0x42||opcode==0x43)?3:2,.data={opcode,0x6b,0x6b}};
 if(opcode==0x42)f.data[1]=0x6c;
 if(opcode==0x43)f.data[1]=0x7a;
 if(!can2_send(&f,step_id[axis-1],false))return false;
 pid_opcode=opcode;info_valid=false;if(opcode==0x42)config_valid=false;
 if(axis==2&&opcode==0x42)extend_open_verified=false;
 if(axis==2&&opcode==0x1a)extend_x_verified=false;
 if(opcode==0x43)system_valid=false;
 pid_axis=(uint8_t)axis;pid_waiting=true;pid_sent=pid_valid=false;pid_next=pid_size=0;pid_requested=now;pid_proof_until=now+2000u;return true;
}
/* Manual pp67,69,72. Whitelisted single-frame read commands only. */
bool MP_QueryMotorInfo(unsigned axis,unsigned opcode,uint32_t now){
 if(opcode!=0x1a&&opcode!=0x1f&&opcode!=0x20&&opcode!=0x23&&opcode!=0x31&&opcode!=0x39)return false;
 return query_settings(axis,now,(uint8_t)opcode);
}
unsigned MP_GetMotorInfoSize(void){return info_valid?info_size:0;}
bool MP_GetMotorInfo(unsigned *axis,unsigned *opcode,uint8_t bytes[5],uint32_t *at){
 *axis=info_axis;*opcode=info_opcode;*at=info_at;memcpy(bytes,info_bytes,5);return info_valid;
}
bool MP_QueryPid(unsigned axis,uint32_t now){return query_settings(axis,now,0x21);}
/* X manual pp95-96: raw/linear encoder and operating values, read-only. */
bool MP_QuerySystem(unsigned axis,uint32_t now){return query_settings(axis,now,0x43);}
bool MP_GetSystem(unsigned *axis,uint8_t bytes[35],uint32_t *at){
 *axis=system_axis;*at=system_at;memcpy(bytes,system_bytes,35);return system_valid;
}
bool MP_QueryConfig(unsigned axis,uint32_t now){return query_settings(axis,now,0x42);}
bool MP_GetConfig(unsigned *axis,uint8_t bytes[35],uint32_t *at){*axis=config_axis;*at=config_at;memcpy(bytes,config_bytes,35);return config_valid;}
bool MP_GetPid(unsigned *axis,uint32_t values[4],uint32_t *at){
 *axis=pid_axis;*at=pid_at;memcpy(values,pid_values,sizeof pid_values);return pid_valid;
}
static void pid_receive(const CanFrame_t *f,uint32_t now){
 if(pid_write_waiting&&pid_write_tx==3&&f->ext&&!f->rtr&&f->id==((uint32_t)step_id[1]<<8)&&f->dlc==3&&f->data[0]==0x4a&&f->data[2]==0x6b&&(uint32_t)(now-pid_write_at)<300u){
  pid_write_waiting=false;pid_write_ack=f->data[1]==2;if(!pid_write_ack)port_fault=true;
 }
 if(!pid_waiting||!pid_sent||(uint32_t)(now-pid_requested)>=500u||!f->ext||f->rtr||
    f->id>>8!=step_id[pid_axis-1]||!f->dlc||f->data[0]!=pid_opcode)return;
 if(pid_opcode!=0x21&&pid_opcode!=0x42&&pid_opcode!=0x43){
  unsigned expected=(pid_opcode==0x1f||pid_opcode==0x20||pid_opcode==0x23)?6u:4u;
  if(pid_opcode==0x1a){if(f->dlc<3||f->dlc>4)return;expected=f->dlc;}
  if((f->id&255u)||f->dlc!=expected||f->data[expected-1]!=0x6b)return;
  memset(info_bytes,0,5);memcpy(info_bytes,f->data+1,expected-1);info_size=(uint8_t)(expected-1);
  if(pid_axis==2&&pid_opcode==0x1a)extend_x_verified=(info_bytes[expected-3]&2u)==0;
  if(mode_unverified&&mode_opcode==0x4b&&pid_axis==2&&pid_opcode==0x23&&
     mode_ack==2&&!mode_waiting&&expected==6&&
     (((uint32_t)info_bytes[0]<<24)|((uint32_t)info_bytes[1]<<16)|
      ((uint32_t)info_bytes[2]<<8)|info_bytes[3])==mode_wanted)mode_unverified=false;
  info_axis=pid_axis;info_opcode=pid_opcode;info_at=now;info_valid=true;pid_waiting=false;return;
 }
 unsigned packet=f->id&255u;
 unsigned packets=pid_opcode==0x21?3:5;
 if(packet>=packets||packet!=pid_next||f->dlc!=(pid_opcode!=0x21?8:(packet<2?8:4))){pid_waiting=false;return;}
 memcpy(pid_bytes+pid_size,f->data+1,f->dlc-1);pid_size+=(uint8_t)(f->dlc-1);pid_next++;
 if(pid_next==packets){
  pid_waiting=false;
  if(pid_opcode==0x43){
   if(pid_size==35&&pid_bytes[0]==37&&pid_bytes[1]==12&&pid_bytes[34]==0x6b){
    memcpy(system_bytes,pid_bytes,35);system_axis=pid_axis;system_at=now;system_valid=true;
   }
   return;
  }
  if(pid_opcode==0x42){
   if(pid_size==35&&pid_bytes[0]==37&&pid_bytes[1]==24&&pid_bytes[34]==0x6b){memcpy(config_bytes,pid_bytes,35);config_axis=pid_axis;config_at=now;config_valid=true;
    if(config_axis==2)extend_open_verified=config_bytes[3]==0&&config_bytes[12]==2&&config_bytes[13]==0x58;
    if(mode_unverified&&mode_opcode==0x46&&config_axis==2&&config_bytes[3]==mode_wanted&&mode_ack==2&&!mode_waiting)mode_unverified=false;}
   return;
  }if(pid_size!=17||pid_bytes[16]!=0x6b)return;
  for(unsigned i=0;i<4;i++)pid_values[i]=((uint32_t)pid_bytes[4*i]<<24)|((uint32_t)pid_bytes[4*i+1]<<16)|((uint32_t)pid_bytes[4*i+2]<<8)|pid_bytes[4*i+3];
  pid_at=now;pid_valid=true;
  if(pid_unverified&&pid_write_ack&&!pid_write_waiting&&pid_axis==2&&pid_values[0]==126640&&pid_values[1]==126640&&pid_values[2]==pid_expected_vkp&&pid_values[3]==pid_expected_ki)pid_unverified=false;
 }
}
static int step_speed_limit(unsigned i,int rpm10){
 (void)rpm10;
#if RC_COMPETITION_ARM
 int ceiling=step_max(i)*11/10;
 int limit=abs(step_command_rpm10[i])*5/4+100;
 /* One 39 ms dispatch period plus 11 ms transport allowance. Compare
  * against the decelerating reference, never against measured overspeed.
  * 0.1 RPM per ms = 100 RPM/s. Absolute ceiling applies throughout. */
 uint32_t age=HAL_GetTick()-decel_at[i];
 if(decel_start[i]&&age<1500u&&rpm10*step_command_rpm10[i]>0){
  int drop=age>50u?(int)((age-50u)*step_accel(i)/100u):0;
  int braking=decel_start[i]-drop+60;
  if(braking>limit)limit=braking;
 }
 if(limit<150)limit=150;
 return limit<ceiling?limit:ceiling;
#else
 int limit=3*abs(step_command_rpm10[i])+10;if(limit<40)limit=40;if(limit>100)limit=100;return limit;
#endif
}
static void step_speed_fault(unsigned i,int16_t rpm10){
 if(!port_fault){fault_reason=1;fault_axis=(uint8_t)(i+1);fault_speed=rpm10;fault_command=step_command_rpm10[i];}
 port_fault=true;(void)MP_Output(0,i+1,0);
}
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
#include "lift_trace.inc"
#endif
static void step_receive(const CanFrame_t *f,uint32_t now){
 if(!f->ext||f->rtr||(f->id&255u)||!f->dlc||f->dlc>8||f->data[f->dlc-1]!=0x6b)return;
 for(unsigned i=0;i<2;i++)if(step_addressed(i)&&f->id==((uint32_t)step_id[i]<<8)){
  if(i==1&&mode_waiting&&mode_sent&&f->dlc==3&&f->data[0]==mode_opcode&&(uint32_t)(now-mode_at)<300u){
   mode_waiting=false;mode_ack=f->data[1];if(mode_ack!=2)port_fault=true;
  }
  if(i==1&&calibration_active&&calibration_tx_complete&&f->dlc==3&&f->data[0]==6){
   calibration_ack=f->data[1];
   if(calibration_ack==2){if(!calibration_aborting)calibration_state=2;}
   else {calibration_state=4;port_fault=true;MP_StopAll();}
  }
  if(i==1 && f->data[0]==0x27 && f->dlc==4 && current_waiting && current_sent &&
     (uint32_t)(now-current_request)<100u){
   current_ma=(uint16_t)((uint16_t)f->data[1]<<8 | f->data[2]);
   current_at=now;
   current_seen=true;
   current_waiting=false;
  }
  /* Manual pp40/43: 02 accepted; 12/22 inhibited at zero/limit; E2/EE rejected.
   * Fail closed on any non-02 F6/FE response, never treat it as stop proof. */
  if(f->dlc==3&&(f->data[0]==0xf6||f->data[0]==0xfe||f->data[0]==0xf3)&&
     f->data[1]!=0x02&&((step_moving|step_stopping|step_enabling)&(1u<<i)))port_fault=true;
  if(f->dlc==4&&f->data[0]==0x3c&&status_waiting[i]&&status_sent[i]&&(uint32_t)(now-status_request[i])<100u){
   step_diag[i].valid++;
   status_waiting[i]=false;step_seen|=(uint8_t)(1u<<i);step_at[i]=now;step_health[i]=f->data[1];step_status[i]=f->data[2];
   if(!AF_ZdtHealthy(step_health[i],step_status[i]))step_prepared&=(uint8_t)~(1u<<i);
   if(i==1&&((step_health[i]&0x3fu)!=3u||(step_status[i]&0x0cu)))extend_open_verified=extend_x_verified=false;
  }
  /* 0x36 position: sign 0/1, 32-bit big-endian magnitude in 0.1 deg, 6B checksum, length 7.
   * Unsolicited, stale, wrong-sign, wrong-length and bad-checksum frames never update the cache. */
  if(f->dlc==7&&f->data[0]==0x36&&f->data[1]<=1&&pos_waiting[i]&&pos_sent[i]&&(uint32_t)(now-pos_request[i])<100u){
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
   lt_store(f,pos_request[i],now);
   lt_schedule(i==0?0x27:0x37,now);
#endif
   pos_waiting[i]=false;
   uint32_t mag=((uint32_t)f->data[2]<<24)|((uint32_t)f->data[3]<<16)|((uint32_t)f->data[4]<<8)|(uint32_t)f->data[5];
   uint8_t bit=(uint8_t)(1u<<i);
   uint32_t gap=now-diag_pos_at[i];
   parked_position&=(uint8_t)~bit;
   if((diag_pos_valid&bit)&&gap>=40u&&gap<200u&&diag_pos_mag[i]==mag&&diag_pos_negative[i]==f->data[1]){
    parked_position|=bit;parked_position_at[i]=diag_pos_at[i];
   }
   diag_pos_mag[i]=mag;
   diag_pos_negative[i]=f->data[1];diag_pos_at[i]=now;diag_pos_valid|=(uint8_t)(1u<<i);
   if(i==1){
    XO_Update(&extend_observer,diag_pos_mag[i],diag_pos_negative[i]!=0,now);
    if(RC_EXTEND_HOST_TRACKING_ENABLED&&(step_moving&2u)&&extend_observer.valid&&
       abs(extend_observer.rpm10)>step_speed_limit(i,extend_observer.rpm10))step_speed_fault(i,extend_observer.rpm10);
   }
  }
  int16_t rpm10;
  if(speed_waiting[i]&&speed_sent[i]&&(uint32_t)(now-speed_request[i])<100u&&AF_ZdtXReadSpeed(f->data,f->dlc,&rpm10)){
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
   lt_speed(f,speed_request[i],now,rpm10);
#endif
   speed_waiting[i]=false;
   /* Live speed diagnostics update outside stopping; they are not stop proof. */
   if(rpm10){stationary_samples[i]=0;moving_samples++;}
   else if(stationary_samples[i]<2&&(!stationary_samples[i]||(uint32_t)(now-stationary_at[i])>=40u)){stationary_samples[i]++;stationary_at[i]=now;}
   uint8_t bit=(uint8_t)(1u<<i);
   uint32_t gap=now-diag_speed_at[i];
   parked_speed&=(uint8_t)~bit;
   if((diag_speed_valid&bit)&&gap>=40u&&gap<200u&&!diag_speed_rpm10[i]&&!rpm10){
    parked_speed|=bit;parked_speed_at[i]=diag_speed_at[i];
   }
   diag_speed_rpm10[i]=rpm10;diag_speed_at[i]=now;diag_speed_valid|=bit;
   if((RC_COMPETITION_ARM||parallel_monitor||(i==1&&RC_EXTEND_HOST_TRACKING_ENABLED))&&(step_moving&(1u<<i))){
    /* Keep an immediate absolute ceiling; sustained ID6 overspeed is measured
       from position above, rather than an isolated native velocity impulse. */
    int limit=(!RC_COMPETITION_ARM&&i==1&&RC_EXTEND_HOST_TRACKING_ENABLED)?step_max(i):step_speed_limit(i,rpm10);
    if(abs(rpm10)>limit)step_speed_fault(i,rpm10);
   }
   if(step_stopping&(1u<<i)){
    if(rpm10)zero_samples[i]=0;
    else if((uint32_t)(now-stop_started[i])>=100u && (uint32_t)(now-stop_started[i])<0x80000000u && (!zero_samples[i]||(uint32_t)(now-zero_at[i])>=40u)){
     zero_at[i]=now;
     if(++zero_samples[i]>=2){
      step_stopping&=(uint8_t)~(1u<<i);
      /* Clear the live setpoint only after two independent stop proofs.
       * The latched fault_command remains available for diagnosis. */
      if(RC_COMPETITION_ARM)step_command_rpm10[i]=0;
     }
    }
   }
  }
 }
}
void MP_SetParallelMonitor(bool enabled){parallel_monitor=enabled;jog_lease=jog_precheck_cancelled=false;if(!enabled){step_reference_active=0;XT_Reset(&extend_tracker);}}
uint8_t MP_StoppedMask(uint32_t now){
 uint8_t result=yaw.state==DM_DONE&&yaw.have_feedback&&yaw.feedback.status==0&&
  fabsf(yaw.feedback.velocity)<.01f&&(uint32_t)(now-yaw.last_rx)<300u?1u:0u;
 if(DM_JogSettled(&yaw,now))result|=1u;
 for(unsigned i=0;i<2;i++)if((step_prepared&(1u<<i))&&!((step_moving|step_stopping|step_enabling)&(1u<<i)) &&
  (step_seen&(1u<<i))&&(uint32_t)(now-step_at[i])<300u)result|=(uint8_t)(1u<<(i+1));
 return result;
}
#define CONTROL_BUSY() (mode_waiting||mode_unverified||calibration_active||pid_unverified||pid_waiting|| \
                        pid_write_waiting||DM_Active(&yaw)||step_stopping!=0||step_enabling!=0||servo_stopping!=0)
bool MP_Busy(void){return yaw_read_waiting||yaw_read_cooling||CONTROL_BUSY();}
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
bool MP_ColdReadClosing(void){
 /* SLCAN C calls MP_StopAll before closing CAN1. A cancelled, cold VBUS
  * probe still occupies the reply slot, but owns no actuators. */
 return yaw_read_cooling&&!yaw_read_waiting&&!yaw_read_valid&&yaw_read_reg==0x3c&&
        yaw.state==DM_IDLE&&!yaw.armed&&!yaw.have_feedback&&!parallel_monitor&&
        !step_moving&&!servo_started&&!CONTROL_BUSY()&&!MP_Fault()&&!CanBridge_IsOpen();
}
#endif
#undef CONTROL_BUSY
bool MP_Fault(void){return port_fault||can2_fault||yaw.state==DM_FAULT;}
static bool yaw_trace_readable(void){
 return !MP_Busy()&&!step_moving&&!servo_started;
}
bool MP_GetYawTraceInfo(MP_YawTraceInfo *info){
 if(!info||!yaw_trace_readable())return false;
 *info=yaw_trace_info;info->trigger_index=65535;
 uint32_t age=info->total-yaw_trace_trigger_total;
 if(info->triggered&&age<info->count)info->trigger_index=(uint16_t)(info->count-1u-age);
 return true;
}
bool MP_GetYawTraceEntry(unsigned index,MP_YawTraceEntry *entry){
 if(!entry||!yaw_trace_readable()||index>=yaw_trace_info.count)return false;
 *entry=yaw_trace[(yaw_trace_head+MP_YAW_TRACE_CAPACITY-yaw_trace_info.count+index)%MP_YAW_TRACE_CAPACITY];
 return true;
}
bool MP_CanKeepPreparation(uint32_t now,uint32_t since){
 /* Read-only. A host-lease reset may reuse both live preparations, never
  * enable a motor, recover a bus, or re-create authorization after a gap. */
 uint32_t interval=now-since;
 if(interval>=0x80000000u||MP_Fault()||MP_Busy()||step_moving||servo_started||parallel_monitor||
    yaw.point_pending||yaw.trial_pending_ms||yaw.armed||step_reference_active||
    !MP_ChassisStoppedSince(now,since)||(MP_ReadyMask(now)&7u)!=7u||
    (parked_speed&parked_position&diag_speed_valid&diag_pos_valid&3u)!=3u)return false;
 if(yaw.state!=DM_IDLE&&(!(MP_StoppedMask(now)&1u)||yaw.state!=DM_DONE||now-yaw.last_rx>=interval))return false;
 for(unsigned i=0;i<2;i++){
  if(diag_speed_rpm10[i]||now-step_at[i]>=interval||
     now-parked_speed_at[i]>=interval||now-parked_position_at[i]>=interval||
     now-parked_speed_at[i]>=300u||now-parked_position_at[i]>=300u||
     now-diag_speed_at[i]>=200u||now-diag_pos_at[i]>=200u)return false;
 }
 return true;
}
bool MP_Reset(void){
 bool recover_bus=can2_fault||(can2_ready&&(mechanism_can2.Instance->ESR&(CAN_ESR_BOFF|CAN_ESR_EPVF)));
 /* A rejected UR while still stopping must not invalidate the ongoing
  * controller. A faulted bus still needs recovery for its pending FE. */
 if(yaw_read_waiting||yaw_read_cooling||calibration_active||mode_waiting||pid_write_waiting||
    step_moving||step_enabling||servo_started||servo_stopping||DM_Active(&yaw)||
    (step_stopping&&!recover_bus))return false;
 yaw_trace_finish();
 pid_waiting=pid_sent=pid_valid=pid_write_ack=config_valid=info_valid=system_valid=false;
 extend_open_verified=extend_x_verified=false;
 stationary_samples[0]=stationary_samples[1]=0;step_reference_active=0;XT_Reset(&extend_tracker);
 step_prepared=0;
 if(recover_bus){
  if(can2_ready){abort_owner(0);(void)HAL_CAN_Stop(&mechanism_can2);}
  yaw_probe_seen=false;yaw_probe_waiting=false;step_seen=0;
  memset(status_waiting,0,sizeof status_waiting);memset(speed_waiting,0,sizeof speed_waiting);
  memset(pos_waiting,0,sizeof pos_waiting);memset(pos_sent,0,sizeof pos_sent);memset(zero_samples,0,sizeof zero_samples);
  diag_reset_tracking();
  can2_ready=init_can2();if(!can2_ready){can2_fault=true;return false;}
  can2_fault=false;can_fault_code=can_fault_owner=can_fault_command=0;can_fault_age=can_fault_tick=can_fault_esr=can_fault_tsr=0;
 }
 if(step_stopping)return false; /* Recovered bus must still prove the pending axes stopped. */
 for(unsigned i=0;i<2;i++)abort_owner(step_id[i]);
 memset(speed_waiting,0,sizeof speed_waiting);memset(speed_sent,0,sizeof speed_sent);
 memset(pos_waiting,0,sizeof pos_waiting);memset(pos_sent,0,sizeof pos_sent);
 diag_reset_tracking(); /* A successful reset invalidates all cached feedback. */
 yaw_read_valid=false;
 port_fault=false;fault_reason=fault_axis=0;fault_speed=fault_command=0;
 if(yaw.state==DM_FAULT||yaw.state==DM_DONE)return DM_Reset(&yaw);
 return true;
}
void MP_StopAll(void){
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
 /* Invalidate the reply, but retain the full 150 ms quarantine. */
 if(yaw.state==DM_IDLE&&yaw_read_reg==0x3c)yaw_read_waiting=yaw_read_valid=false;
#endif
 if(calibration_active&&!calibration_aborting){
  calibration_aborting=true;calibration_state=4;port_fault=true;
  (void)MP_Output(0,MR_EXTEND,0);
 }

 uint8_t preparing=step_enabling;
 step_enabling=step_enable_sent=0;
 uint32_t now=HAL_GetTick();
 if(can2_ready&&DM_Active(&yaw)){
  /* Stop/cancel is also used for ordinary mouse release and focus loss. */
  if(yaw.manual&&yaw.state>=DM_PRECHECK&&yaw.state<=DM_WAIT_ENABLED)
   (void)DM_CancelManual(&yaw,now);
  else DM_Stop(&yaw,now);
 }
 /* US after a completed run is an explicit zero/new-intent boundary.
  * An ignored late nonzero renewal alone must never authorize another run. */
 if(yaw.state==DM_DONE)(void)DM_ManualJog(&yaw,0,now);
 for(unsigned i=0;i<2;i++)if((step_moving|preparing)&(1u<<i))(void)MP_Output(0,i+1,0);
 for(unsigned i=0;i<3;i++)if(servo_started&(1u<<i))(void)MP_Output(0,i+3,0);
 yaw_trace_finish();
}
bool MP_EnableAxis(unsigned axis,uint32_t now){
 if(axis!=MR_LIFT&&axis!=MR_EXTEND)return false;
 unsigned i=axis-1u;
 if(i==1&&RC_EXTEND_HOST_TRACKING_ENABLED&&(!extend_open_verified||!extend_x_verified||
    !(diag_pos_valid&2u)||!(diag_speed_valid&2u)||diag_speed_rpm10[1]||
    (uint32_t)(now-diag_pos_at[1])>=300u||(uint32_t)(now-diag_speed_at[1])>=300u))return false;
 if(!can2_ready||MP_Fault()||MP_Busy()||step_moving||!step_configured(i)||
  !(step_seen&(1u<<i))||(uint32_t)(now-step_at[i])>=300u||!AF_ZdtHealthy(step_health[i],step_status[i]|1u))return false;
 /* Enabled is not evidence of zero speed (e.g. after an MCU-only reset). */
 step_prepared&=(uint8_t)~(1u<<i);
 if(!MP_Output(0,axis,0))return false;
 step_enabling|=(uint8_t)(1u<<i);step_enable_sent&=(uint8_t)~(1u<<i);enable_started[i]=now;
 return true;
}
void MP_EmergencyStop(uint32_t now){
 DM_Emergency(&yaw,DM_EMERGENCY,now);
 MP_StopAll();
}
static void calibration_progress(uint32_t now){
 if(!calibration_active)return;
 bool thermal=(step_seen&2u)&&(uint32_t)(now-step_at[1])<300u&&(step_health[1]&0x30u);
 if(!calibration_aborting&&((uint32_t)(now-calibration_started)>=120000u||thermal)){
  calibration_state=4;port_fault=true;MP_StopAll();
 }
 bool parked=calibration_tx_complete&&(calibration_ack==2||calibration_aborting)&&!step_moving&&!step_stopping&&!step_enabling&&
  (diag_speed_valid&2u)&&diag_speed_rpm10[1]==0&&stationary_samples[1]>=2&&
  (uint32_t)(now-diag_speed_at[1])<200u&&(step_seen&2u)&&
  (uint32_t)(now-step_at[1])<200u&&(step_health[1]&0x3fu)==3u&&!(step_status[1]&0x0cu);
 if(!parked){calibration_quiet=false;return;}
 if(!calibration_quiet){calibration_quiet=true;calibration_quiet_since=now;return;}
 /* Admission ACK is not completion. Observe fresh healthy standstill for 5 s,
    and a 30 s minimum service interval before releasing the maintenance lock. */
 if((uint32_t)(now-calibration_started)>=30000u&&(uint32_t)(now-calibration_quiet_since)>=5000u){
  calibration_active=false;
  if(!calibration_aborting)calibration_state=3;
 }
}
static void invalidate_extend_preparation(uint32_t now){
 /* Inspect existing timestamps before RX can cover a drive restart/gap.
    A slow settings query does not preserve a stale motion authorization. */
 if(RC_EXTEND_HOST_TRACKING_ENABLED&&(extend_open_verified||extend_x_verified)&&
    (!(diag_pos_valid&2u)||!(diag_speed_valid&2u)||(uint32_t)(now-diag_pos_at[1])>=300u||
     (uint32_t)(now-diag_speed_at[1])>=300u||(uint32_t)(now-step_at[1])>=300u)){
  extend_open_verified=extend_x_verified=false;step_prepared&=(uint8_t)~2u;
 }
}
void MP_Service(uint32_t now){
 if(yaw_read_waiting&&(uint32_t)(now-yaw_read_requested)>=100u)yaw_read_waiting=false;
 if(yaw_read_cooling&&(uint32_t)(now-yaw_read_requested)>=150u)yaw_read_cooling=false;

 for(unsigned i=0;i<3;i++)if((servo_stopping&(1u<<i))&&(uint32_t)(now-servo_stop_at[i])>=100u){
  /* Commissioning requires verifying signal-loss stops this specific servo. */
  TIM4->CCER&=~(1u<<(4*i));GPIO_InitTypeDef g={0};g.Pin=GPIO_PIN_12<<i;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_PULLDOWN;HAL_GPIO_Init(GPIOD,&g);
  servo_stopping&=(uint8_t)~(1u<<i);servo_started&=(uint8_t)~(1u<<i);
 }
 if(!can2_ready)return;
 if(mode_waiting&&(uint32_t)(now-mode_at)>=300u){mode_waiting=false;port_fault=true;}
 if(pid_write_waiting&&(uint32_t)(now-pid_write_at)>=300u){pid_write_waiting=false;port_fault=true;}
 bool delayed=have_service&&(uint32_t)(now-last_service)>30u;
 have_service=true;last_service=now;
 if(delayed){
  step_seen=0;yaw_probe_seen=false;yaw_probe_waiting=false;
  memset(status_waiting,0,sizeof status_waiting);memset(speed_waiting,0,sizeof speed_waiting);
  memset(pos_waiting,0,sizeof pos_waiting);memset(pos_sent,0,sizeof pos_sent);
  diag_invalidate(); /* Pre-gap feedback must never look live. */
  if(step_moving||step_enabling||DM_Active(&yaw))can_fault(1);
 }
 if(mechanism_can2.Instance->ESR&(CAN_ESR_BOFF|CAN_ESR_EPVF))can_fault(2);
 if(__HAL_CAN_GET_FLAG(&mechanism_can2,CAN_FLAG_FOV0))can_fault(3);
 /* Snapshot completion bits before clearing W1C flags, including multiple completions. */
 collect_tx_completions();
 for(unsigned i=0;i<3;i++)if(pending[i]){
  if((uint32_t)(now-pending_at[i])>=20u){if(!can2_fault){can_fault_age=now-pending_at[i];can_fault_owner=pending_owner[i];can_fault_command=pending_command[i];}can_fault(4);abort_owner(pending_owner[i]);}
 }
 uint8_t negative,positive;MP_Limits(&negative,&positive);
 if(DM_Active(&yaw)&&(((yaw.command_velocity<0||yaw.servo_velocity<0)&&(negative&1u))||
    ((yaw.command_velocity>0||yaw.servo_velocity>0)&&(positive&1u))))DM_Emergency(&yaw,DM_EMERGENCY,now);
 if(can2_fault){
  step_prepared=0;
  if(DM_Active(&yaw))DM_Emergency(&yaw,DM_TX_ERROR,now);
  MP_StopAll();
 }
 invalidate_extend_preparation(now);
 yaw_trace_finish(); /* An earlier limit/bus fault precedes queued RX. */
 /* Dispatch before emitting new queries, so old queued frames cannot answer a new request. */
 for(unsigned i=0;i<8&&HAL_CAN_GetRxFifoFillLevel(&mechanism_can2,CAN_RX_FIFO0);i++){
  CAN_RxHeaderTypeDef h;CanFrame_t f={0};if(HAL_CAN_GetRxMessage(&mechanism_can2,CAN_RX_FIFO0,&h,f.data)!=HAL_OK){can_fault(6);break;}
  if(h.IDE==CAN_ID_EXT && h.RTR==CAN_RTR_DATA){
   for(unsigned a=0;a<2;a++)if((h.ExtId>>8)==step_id[a])observe_step(a,h.ExtId,h.DLC,f.data,now);
  }
  if(can2_fault||delayed||h.RTR!=CAN_RTR_DATA||h.DLC>8)continue;
  f.id=h.IDE==CAN_ID_EXT?h.ExtId:h.StdId;f.ext=h.IDE==CAN_ID_EXT;f.dlc=(uint8_t)h.DLC;
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
  lt_mark(now);
  if(f.ext)lt_receive(&f,now);
#endif
  if(f.ext){pid_receive(&f,now);step_receive(&f,now);}
  else if(yaw_configured()&&f.id==RC_YAW_MASTER_ID&&f.dlc==8){
   if(yaw_probe_waiting&&(uint32_t)(now-yaw_probe_tx)<100u&&f.data[0]==RC_YAW_CAN_ID&&f.data[1]==0&&f.data[2]==0x33&&f.data[3]==0x0a&&f.data[4]>=1&&f.data[4]<=4&&f.data[5]==0&&f.data[6]==0&&f.data[7]==0){yaw_probe_seen=true;yaw_probe_at=now;yaw_probe_waiting=false;}
   if(yaw_read_waiting&&(uint32_t)(now-yaw_read_requested)<100u&&f.data[0]==RC_YAW_CAN_ID&&f.data[1]==0&&f.data[2]==0x33&&f.data[3]==yaw_read_reg){
    memcpy(&yaw_read_raw,f.data+4,4);yaw_read_at=now;yaw_read_valid=true;yaw_read_waiting=false;
   }
   DM_Frame dm={.id=(uint16_t)f.id,.len=8};memcpy(dm.data,f.data,8);
   yaw_trace_feedback(&dm,now);DM_OnFrame(&yaw,&dm,now);yaw_trace_finish();
   if(yaw.state==DM_DONE&&yaw.have_feedback&&yaw.last_rx==now&&yaw.feedback.status==0&&fabsf(yaw.feedback.velocity)<.05f){yaw_probe_seen=true;yaw_probe_at=now;}
  }
 }
 __HAL_CAN_CLEAR_FLAG(&mechanism_can2,CAN_FLAG_FOV0);
 if(RC_COMPETITION_ARM||parallel_monitor||RC_EXTEND_HOST_TRACKING_ENABLED){
  for(unsigned i=0;i<2;i++)if((RC_COMPETITION_ARM||parallel_monitor||(i==1&&RC_EXTEND_HOST_TRACKING_ENABLED))&&(step_moving&(1u<<i))&&(uint32_t)(now-step_run_at[i])>=(RC_COMPETITION_ARM?150u:400u) &&
   (!(diag_speed_valid&(1u<<i))||!(diag_pos_valid&(1u<<i))||
    (uint32_t)(now-diag_speed_at[i])>=(RC_COMPETITION_ARM?150u:300u)||(uint32_t)(now-diag_pos_at[i])>=(RC_COMPETITION_ARM?150u:300u)))port_fault=true;
 }
 invalidate_extend_preparation(now);
 if(port_fault){step_prepared=0;MP_StopAll();}
 calibration_progress(now);
 DM_Poll(&yaw,now);
 yaw_trace_finish();
 for(unsigned i=0;i<2;i++)if(step_stopping&(1u<<i)){
  if((uint32_t)(now-stop_started[i])>=500u)port_fault=true;
  if((uint32_t)(now-stop_retry[i])>=50u){
   stop_retry[i]=now;(void)step_stop(i);
   /* Fresh zero-speed reads use the same staggered scheduler below. */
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
 /* One reply-producing optional request per slot. PID fragments are isolated. */
 if(pid_waiting&&(uint32_t)(now-pid_requested)>=500u){pid_waiting=pid_sent=pid_valid=false;}
 bool monitor=calibration_active||parallel_monitor||step_prepared||step_stopping||step_enabling||(int32_t)(pid_proof_until-now)>0;
 if(!can2_fault&&!mode_waiting&&!pid_waiting&&!pid_write_waiting&&
    (!have_priority_tx||(uint32_t)(now-last_priority_tx)>=2u)&&
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
    (!lt_is_chassis()||lt_free(now))&&
#endif
    (uint32_t)(now-last_query)>=(monitor?10u:25u)){
  last_query=now;
  if(yaw_configured()&&!yaw_read_waiting&&!DM_Active(&yaw)&&yaw.state!=DM_FAULT&&(uint32_t)(now-yaw_probe_tx)>=200u&&HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)>1u){
   DM_Frame read={.id=0x7ff,.len=4,.data={RC_YAW_CAN_ID,0,0x33,0x0a}};
   if(yaw.state==DM_DONE&&yaw.have_feedback&&yaw.mode>=1&&yaw.mode<=4&&!yaw.mode_uncertain){
    DM_Frame stopped={.id=DM_ControlId(RC_YAW_CAN_ID,yaw.mode),.len=8,.data={255,255,255,255,255,255,255,253}};
    if(yaw_send(0,&stopped))yaw_probe_tx=now;
   }else if(yaw_send(0,&read)){yaw_probe_tx=now;yaw_probe_waiting=true;}
  }else{
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL
   if(due_stop_query(now))return;
#endif
   bool sample_current=(parallel_monitor||calibration_active) && !step_stopping && !step_enabling;
   unsigned slots=sample_current?7u:(monitor?6u:2u);
   unsigned slot=(query_slot++)%slots;
   unsigned axis=slot==6?1u:(slot<2?slot:(slot-2)/2);
   uint8_t code=slot==6?0x27:(slot<2?0x3c:((slot&1u)?0x36:0x35));
   if(step_addressed(axis))(void)step_query(axis,code,now);
  }
 }

#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
 lt_drain(now);
 lt_service(now);
#endif
}
static int32_t milli(float v){return (int32_t)(v*1000.0f);}
void MP_GetYawPointStatus(MP_YawPointStatus *s,uint32_t now){
 if(!s)return;
 bool fresh=yaw.have_feedback&&(uint32_t)(now-yaw.last_rx)<DM_FEEDBACK_MS;
 *s=(MP_YawPointStatus){.state=(uint8_t)yaw.state,.fault=(uint8_t)yaw.fault,.valid=fresh,
  .holding=yaw.state==DM_HOLDING,.arrived=fresh&&yaw.state==DM_HOLDING&&yaw.point_arrived,
  .goal_urad=yaw_micro(yaw.target_position),.error_urad=yaw.have_feedback?yaw_micro(yaw.target_position-yaw.feedback.position):0,
  .velocity_mrad_s=milli(yaw.feedback.velocity),.feedback_at=yaw.last_rx};
}
void MP_GetDiagnostics(MP_Diagnostics *d,uint32_t now){
 if(!d)return;
 memset(d,0,sizeof(*d));
 d->port_fault=port_fault?1u:0u;
 d->position_loop_mask=step_reference_active;
 d->fault_reason=fault_reason;d->fault_axis=fault_axis;d->fault_speed=fault_speed;d->fault_command=fault_command;
 d->can2_fault=can2_fault?1u:0u;
 d->can_fault_code=can_fault_code;d->can_fault_owner=can_fault_owner;d->can_fault_command=can_fault_command;d->can_fault_tick=can_fault_tick;d->can_fault_age=can_fault_age;d->can_fault_esr=can_fault_esr;d->can_fault_tsr=can_fault_tsr;
 d->step_stopping=step_stopping;
 d->zero_samples[0]=zero_samples[0];d->zero_samples[1]=zero_samples[1];
 d->speed_valid=diag_speed_valid;d->pos_valid=diag_pos_valid;
 d->moving_samples=moving_samples;
 d->extension_speed_observed_valid=extend_observer.valid&&(diag_pos_valid&2u)&&(uint32_t)(now-diag_pos_at[1])<300u;
 d->extension_speed_observed_rpm10=extend_observer.rpm10;
 d->extension_speed_observed_at=diag_pos_at[1];
 d->extension_current_valid=current_seen && (uint32_t)(now-current_at)<300u;
 d->extension_current_ma=current_ma;
 d->extension_current_at=current_at;
 for(unsigned i=0;i<2;i++){
  d->command_rpm10[i]=step_command_rpm10[i];d->position_error_mdeg[i]=(int32_t)(step_reference_error[i]*1000);
  d->speed_rpm10[i]=diag_speed_rpm10[i];
  d->speed_at[i]=diag_speed_at[i];
  d->pos_mag[i]=diag_pos_mag[i];
  d->pos_negative[i]=diag_pos_negative[i];
  d->pos_at[i]=diag_pos_at[i];
 }
 d->yaw_state=(uint8_t)yaw.state;d->yaw_fault=(uint8_t)yaw.fault;d->yaw_fault_velocity_mrad_s=milli(yaw.fault_velocity);
 d->yaw_mode=yaw.mode;d->yaw_mode_verified=yaw.mode_verified?1u:0u;
 d->yaw_target_urad=yaw_micro(yaw.target_position);
 d->yaw_error_urad=yaw.have_feedback?yaw_micro(yaw.target_position-yaw.feedback.position):0;
 d->yaw_hold_error_urad=yaw_micro(yaw.pre_disable_error);
 d->yaw_off_error_urad=yaw_micro(yaw.post_disable_error);
 d->yaw_have_feedback=yaw.have_feedback?1u:0u;
 d->yaw_target_mrad=milli(yaw.target_position);
 d->yaw_peak_urad_s=yaw_trace_info.peak_velocity_urad_s;
 d->yaw_command_mrad_s=milli(yaw.command_velocity);
 d->yaw_error_mrad=yaw.have_feedback?milli(yaw.target_position-yaw.feedback.position):0;
 if(yaw.have_feedback){
  d->yaw_position_mrad=milli(yaw.feedback.position);
  d->yaw_velocity_mrad_s=milli(yaw.feedback.velocity);
  d->yaw_torque_mnm=milli(yaw.feedback.torque);
 }
 d->yaw_command_limit=DM_COMMAND_LIMIT_RAD_S;d->yaw_raw_speed_limit=DM_RAW_SPEED_LIMIT_RAD_S;d->yaw_trial_travel_limit=DM_TRIAL_TRAVEL_RAD;
 d->yaw_gear_ratio=yaw.gear_ratio;d->yaw_native_accel=yaw.native_accel;d->yaw_native_decel=yaw.native_decel;
 d->yaw_native_max_speed=yaw.native_max_speed;
 d->yaw_speed_kp=yaw.native_speed_kp;d->yaw_speed_ki=yaw.native_speed_ki;
 d->yaw_position_kp=yaw.native_position_kp;d->yaw_position_ki=yaw.native_position_ki;
 d->yaw_damping=yaw.native_damping;d->yaw_filter_bw=yaw.native_filter_bw;
 d->yaw_stop_duration_ms=yaw.stop_duration_ms;d->yaw_stop_budget_ms=yaw.stop_budget_ms;
 d->yaw_positioning=DM_UsesPositionTarget(&yaw)?1u:0u;
 d->yaw_point=yaw.point_pending||yaw.point_active;d->yaw_point_delta_urad=(int32_t)lroundf(yaw.point_plan.delta*1e6f);
 d->yaw_point_delay_ms=RC_YAW_POINT_DELAY_MS;
 d->yaw_remote=RC_YAW_HIGH_SPEED_OPERATION;
 d->yaw_holding=yaw.state==DM_HOLDING;d->yaw_arrived=yaw.point_arrived;
 d->yaw_settle_tolerance=yaw.settle_tolerance;
 d->yaw_trial_pending_ms=yaw.trial_pending_ms;d->yaw_trial_run_ms=yaw.trial_run_ms;
 d->yaw_trial_window_active=yaw.trial_window_active?1u:0u;d->yaw_trial_limit_ms=DM_TRIAL_ENABLE_MS;
 d->yaw_run_at=yaw.run_at;d->yaw_enabled_at=yaw.enabled_at;
 d->yaw_trial_stop_at=yaw.stop_started;d->yaw_trial_dwell_complete=yaw.trial_dwell_complete?1u:0u;
 d->yaw_last_rx=yaw.last_rx;
 d->yaw_supply_uv_mv=isfinite(yaw.supply_uv)&&yaw.supply_uv>0&&yaw.supply_uv<1000?milli(yaw.supply_uv):-1;
 d->yaw_supply_mv=isfinite(yaw.supply_voltage)&&yaw.supply_voltage>0&&yaw.supply_voltage<1000?milli(yaw.supply_voltage):-1;
 d->yaw_parameter_register=yaw.parameter_register;
 d->yaw_parameter_bits=yaw.parameter_bits;d->yaw_parameter_at=yaw.parameter_at;
 /* One extra read-only query per call, rotating 0x35/0x36 per axis at >=25 ms.
  * Boot emits none; every query still leaves one mailbox free for motion/stop. */
 if(can2_ready&&!can2_fault&&!calibration_active&&!parallel_monitor&&!step_prepared&&!step_stopping&&!step_enabling&&!mode_waiting&&!pid_waiting&&!pid_write_waiting&&(int32_t)(pid_proof_until-now)<=0&&(!have_diag_query||(uint32_t)(now-diag_query_at)>=25u)){
#if defined(RC_LIFT_TRACE) && RC_LIFT_TRACE
  if(lt_is_chassis()){
   lt_deferred=true;lt_deferred_at=diag_query_at=now;have_diag_query=true;
   lt_drain(now);return;
  }
#endif
  unsigned slot=diag_query_slot++%5u;
  unsigned axis=slot==4?1u:slot>>1u;
  uint8_t command=slot==4?0x27:((slot&1u)?0x36:0x35);
  if(step_addressed(axis))(void)step_query(axis,command,now);
  diag_query_at=now;have_diag_query=true;
 }
}

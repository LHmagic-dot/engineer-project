#include "dm_j4310_yaw_guard.h"
#include <math.h>
#include <string.h>
#if defined(RC_ENCODER_MANUAL) && RC_ENCODER_MANUAL && RC_YAW_HIGH_SPEED_OPERATION && \
    RC_YAW_TELEOP_VELOCITY && !RC_YAW_COMMISSIONING && !RC_YAW_HIGH_SPEED_TRIAL
#define DM_LINKED_JOG 1
#else
#define DM_LINKED_JOG 0
#endif
_Static_assert(sizeof(float)==4,"Native packets require float32");
enum {PH_READ,PH_WRITE,PH_BACK,PH_PROVE_WRITE,PH_PROVE_MODE,PH_OFF,PH_RECHECK};
static const uint8_t reads[]={0x0a,0x14,0,0x3c,0x15,0x16,0x17,3,9,0x19,0x1a,0x1b,0x1c,0x1f,0x20,4,5,6};
static const uint8_t writes[]={0x16,3,9,4,5,6,
#if RC_YAW_NATIVE_KI_TUNING
 0x1a,
#endif
#if RC_YAW_NATIVE_KP_TUNING
 0x19,
#endif
#if RC_YAW_NATIVE_BW_TUNING
 0x20,
#endif
 0x0a};
enum {DM_WRITE_COUNT=sizeof writes};
static uint32_t bits(float f){uint32_t u;memcpy(&u,&f,4);return u;}
static float number(uint32_t u){float f;memcpy(&f,&u,4);return f;}
static uint32_t get32(const uint8_t *p){return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static void put32(uint8_t *p,uint32_t u){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(u>>(8*i));}
static bool limits_ok(DM_Limits l){return isfinite(l.pmax)&&isfinite(l.vmax)&&isfinite(l.tmax)&&l.pmax>0&&l.pmax<=1000&&l.vmax>0&&l.vmax<=1000&&l.tmax>0&&l.tmax<=1000;}
uint16_t DM_ControlId(uint16_t id,uint8_t mode){return id>=1&&id<=15&&mode>=1&&mode<=4?(uint16_t)(id+0x100u*(mode-1u)):0;}
bool DM_PackPositionVelocity(uint16_t id,float p,float v,DM_Frame *out){
 if(!out||id<1||id>15||!isfinite(p)||fabsf(p)>1000||!isfinite(v)||v<=0||v>DM_COMMAND_LIMIT_RAD_S)return false;
 *out=(DM_Frame){.id=DM_ControlId(id,2),.len=8};put32(out->data,bits(p));put32(out->data+4,bits(v));return true;
}
bool DM_PackVelocity(uint16_t id,float velocity,DM_Frame *out){
 if(!out||id<1||id>15||!isfinite(velocity)||fabsf(velocity)>DM_COMMAND_LIMIT_RAD_S)return false;
 *out=(DM_Frame){.id=DM_ControlId(id,3),.len=4};put32(out->data,bits(velocity));return true;
}
static float decode(uint32_t u,float max,unsigned n){return (float)u*(2*max)/(float)((1u<<n)-1u)-max;}
bool DM_DecodeFeedback(const DM_Frame *f,uint16_t id,uint16_t master,DM_Limits l,DM_Feedback *out){
 if(!f||!out||f->id!=master||f->len!=8||id<1||id>15||(f->data[0]&15u)!=id||!limits_ok(l))return false;
 out->position=decode(((uint32_t)f->data[1]<<8)|f->data[2],l.pmax,16);
 out->velocity=decode(((uint32_t)f->data[3]<<4)|(f->data[4]>>4),l.vmax,12);
 out->torque=decode(((uint32_t)(f->data[4]&15u)<<8)|f->data[5],l.tmax,12);
 out->status=f->data[0]>>4;out->mos_c=f->data[6];out->rotor_c=f->data[7];return true;
}
bool DM_IsParameterReply(const DM_Controller *m,const DM_Frame *f){
 if(!m||!f||f->id!=m->config.master_id||f->len!=8||f->data[0]!=m->config.motor_id||f->data[1]!=0||(f->data[2]!=0x33&&f->data[2]!=0x55))return false;
 for(unsigned i=0;i<sizeof reads;i++)if(f->data[3]==reads[i])return true;
 return false;
}
float DM_Smooth(float x){if(x<=0)return 0;if(x>=1)return 1;return x*x*x*(10+x*(-15+6*x));}
float DM_ProfileVelocity(uint32_t t,float v){if(t<DM_RAMP_MS)return v*DM_Smooth((float)t/DM_RAMP_MS);if(t<DM_RAMP_MS+DM_HOLD_MS)return v;if(t<2u*DM_RAMP_MS+DM_HOLD_MS)return v*(1-DM_Smooth((float)(t-DM_RAMP_MS-DM_HOLD_MS)/DM_RAMP_MS));return 0;}
static bool config_ok(const DM_Controller *m){
 DM_Config c=m->config;if(!m->send||c.motor_id<1||c.motor_id>15||c.master_id>=0x7ff||!isfinite(c.velocity)||fabsf(c.velocity)>DM_COMMAND_LIMIT_RAD_S||!isfinite(c.current_fraction)||c.current_fraction<.01f||c.current_fraction>.1f)return false;
 for(uint8_t mode=1;mode<=4;mode++)if(c.master_id==DM_ControlId(c.motor_id,mode))return false;
 return true;
}
static void state(DM_Controller *m,DM_State s,uint32_t now){m->state=s;m->state_at=now;m->stable=false;}
void DM_Init(DM_Controller *m,DM_Config c,DM_Send send,void *user){memset(m,0,sizeof *m);m->config=c;m->send=send;m->user=user;m->mode_uncertain=true;m->candidate_mask=15;}
bool DM_Active(const DM_Controller *m){return (m->state>=DM_PRECHECK&&m->state<=DM_WAIT_OFF)||m->state==DM_HOLDING;}
static bool disable(DM_Controller *m,uint32_t now){
 if(m->config.motor_id<1||m->config.motor_id>15||!m->send){m->last_tx=now;return false;}
 uint8_t mask=m->mode_uncertain?m->candidate_mask:(m->mode>=1&&m->mode<=4?(uint8_t)(1u<<(m->mode-1u)):15u);if(!mask)mask=15;
 unsigned selected=0;for(unsigned n=0;n<4;n++){unsigned i=(m->stop_candidate+n)%4;if(mask&(1u<<i)){selected=i;break;}}
 m->stop_candidate=(uint8_t)((selected+1u)%4u);
 DM_Frame f={.id=DM_ControlId(m->config.motor_id,(uint8_t)(selected+1u)),.len=8};memset(f.data,255,8);f.data[7]=0xfd;
 m->last_tx=now;bool ok=m->send&&m->send(m->user,&f);if(ok)m->proof_tx=true;
 if(!ok&&m->state!=DM_FAULT)DM_Emergency(m,DM_TX_ERROR,now);
 return ok;
}
void DM_Emergency(DM_Controller *m,DM_Fault fault,uint32_t now){
 if(m->state==DM_FAULT)return;
 m->now=now;m->fault_velocity=m->have_feedback?m->feedback.velocity:0;m->fault=fault;m->command_velocity=0;m->jog_hold=false;m->linked_reversal=false;
 m->armed=false;m->waiting=false;m->manual_cancel=true;m->intent_latched=true;m->prepared=false;m->mode_verified=false;m->point_arrived=false;
 state(m,DM_FAULT,now);(void)disable(m,now);
}
static bool submit(DM_Controller *m,const DM_Frame *f,uint32_t now){m->last_tx=now;if(m->send&&m->send(m->user,f))return true;DM_Emergency(m,DM_TX_ERROR,now);return false;}
static bool request(DM_Controller *m,uint8_t opcode,uint8_t reg,uint32_t data,uint32_t now){
 DM_Frame f={.id=0x7ff,.len=opcode==0x55?8:4,.data={(uint8_t)m->config.motor_id,0,opcode,reg}};
 if(opcode==0x55){if(m->manual_cancel)return false;put32(f.data+4,data);if(reg==0x0a){m->mode_uncertain=true;m->candidate_mask|=(uint8_t)(1u<<(DM_NATIVE_MODE-1u));}}
 m->request_opcode=opcode;m->request_register=reg;m->request_bits=data;m->request_at=now;m->waiting=true;
 return submit(m,&f,now);
}
static float speed_cap(const DM_Controller *m){return fminf(DM_COMMAND_LIMIT_RAD_S,m->native_max_speed/m->gear_ratio);}
bool DM_UsesPositionTarget(const DM_Controller *m){return (m->jog_hold&&m->state==DM_HOLDING)||m->point_active||!(RC_YAW_TELEOP_VELOCITY&&m->manual);}
float DM_CommandAdvance(const DM_Controller *m,uint32_t now,uint32_t window){
 if(!m||window>30)return 0;
 float advance=0;uint32_t covered=0;
 for(unsigned n=0;n<m->command_history_count;n++){
  unsigned i=(m->command_history_head+3u-n)%4u;uint32_t age=now-m->command_history_at[i];
  uint32_t end=age<window?age:window;
  if(end<covered)return 0;
  advance+=m->command_history_v[i]*(float)(end-covered)*.001f;covered=end;
  if(covered==window)break;
 }
 return advance;
}
static bool position_frame(DM_Controller *m,float p,float speed,uint32_t now){
 DM_Frame f;float cap=speed_cap(m);
 if(m->mode!=DM_NATIVE_MODE||!m->mode_verified||m->mode_uncertain||!isfinite(p)||fabsf(p)>m->limits.pmax||!isfinite(cap)||cap<=0){
  DM_Emergency(m,DM_BAD_CONFIG,now);return false;}
#if RC_YAW_NATIVE_SPEED_SERVO
 (void)speed;
 /* One host trajectory: velocity feedforward plus bounded encoder position
  * correction. No additional native moving-position planner is involved. */
 float requested=0;
 if(m->state==DM_RUNNING||m->state==DM_STOPPING||m->state==DM_SETTLING||m->state==DM_HOLDING){
  float error=p-m->feedback.position;
  if(m->point_active)error-=DM_CommandAdvance(m,now,RC_YAW_POINT_DELAY_MS);
  bool holding=m->state==DM_SETTLING||m->state==DM_HOLDING;
  if(!DM_UsesPositionTarget(m)){
   requested=holding?0:m->command_velocity;
  }else if(!holding||fabsf(error)>m->settle_tolerance){
   requested=(holding?0:m->command_velocity)+4.0f*error;
   float correction_cap=holding?fminf(cap,.05f):cap;
   requested=fmaxf(-correction_cap,fminf(correction_cap,requested));
  }
 }
 if(m->state==DM_RUNNING||m->state==DM_STOPPING||m->state==DM_SETTLING||m->state==DM_HOLDING){
  uint32_t gap=now-m->servo_at;
  float elapsed=(float)gap*.001f;
  float rate=fminf(m->native_accel,-m->native_decel)*1000.0f/m->gear_ratio;
  if(!isfinite(rate)||rate<=0||!isfinite(elapsed)||gap>DM_MAX_GAP_MS){DM_Emergency(m,DM_LOOP_LATE,now);return false;}
  float change=rate*elapsed;
  requested=m->servo_velocity+fmaxf(-change,fminf(change,requested-m->servo_velocity));
 }
 m->servo_velocity=requested;m->servo_at=now;
 if(!DM_PackVelocity(m->config.motor_id,requested,&f)){DM_Emergency(m,DM_BAD_CONFIG,now);return false;}
#else
 if(!DM_PackPositionVelocity(m->config.motor_id,p,fminf(cap,fmaxf(.001f,speed)),&f)){
  DM_Emergency(m,DM_BAD_CONFIG,now);return false;}
#endif
 bool accepted=submit(m,&f,now);
#if RC_YAW_NATIVE_SPEED_SERVO
 if(accepted){unsigned i=m->command_history_head;m->command_history_at[i]=now;m->command_history_v[i]=requested;
  m->command_history_head=(uint8_t)((i+1u)%4u);if(m->command_history_count<4)m->command_history_count++;}
#endif
 return accepted;
}
static bool enable(DM_Controller *m,uint32_t now){
 if(m->manual_cancel||!m->prepared||!m->mode_verified||m->mode_uncertain||m->mode!=DM_NATIVE_MODE)return false;
 DM_Frame f={.id=DM_ControlId(m->config.motor_id,DM_NATIVE_MODE),.len=8};memset(f.data,255,8);f.data[7]=0xfc;m->enabled_at=now;
 if((m->trial_run_ms&&(!m->point_hold||RC_YAW_COMMISSIONING))||(RC_YAW_COMMISSIONING&&RC_YAW_HIGH_SPEED_OPERATION))m->trial_window_active=true;
 return submit(m,&f,now);
}
static void begin_proof(DM_Controller *m,uint8_t phase,uint32_t now){
 bool reuse=m->proof_tx&&(m->state==DM_WAIT_DISABLED||m->state==DM_WAIT_OFF)&&(uint32_t)(now-m->last_tx)<20u;
 m->phase=phase;m->waiting=false;m->zero_samples=0;m->zero_at=now;m->proof_after=now;m->proof_tx=false;
 state(m,phase==PH_OFF?DM_WAIT_OFF:DM_WAIT_DISABLED,now);
 if(reuse)m->proof_tx=true;else (void)disable(m,now);
}
static void finish_disabled(DM_Controller *m,uint32_t now){
 if(!m->have_position){m->target_position=m->final_target=m->feedback.position;m->pre_disable_error=0;}
 m->post_disable_error=m->final_target-m->feedback.position;m->armed=false;m->command_velocity=0;
 m->trial_window_active=false;
 m->prepared=m->mode==DM_NATIVE_MODE&&m->mode_verified&&!m->mode_uncertain&&!m->manual_cancel;
 state(m,DM_DONE,now);
}
static void begin(DM_Controller *m,uint32_t now,bool only){
 DM_Config c=m->config;DM_Send send=m->send;void *user=m->user;uint32_t pending=m->trial_pending_ms;
 YP_Plan plan=m->point_plan;bool point=m->point_pending,hold=m->point_hold;DM_Init(m,c,send,user);
 if(point){m->point_plan=plan;m->point_pending=only;m->point_active=!only;m->point_hold=hold;}
 if(only)m->trial_pending_ms=pending;else m->trial_run_ms=pending;
 m->prepare_only=only;m->armed=!only;m->now=m->last_poll=m->run_at=now;m->last_tx=now-DM_PERIOD_MS;m->phase=PH_READ;
 state(m,DM_PRECHECK,now);
}
static bool pending_valid(const DM_Controller *m){
 if(m->point_pending)return RC_YAW_NATIVE_SPEED_SERVO&&DM_HIGH_SPEED_ENABLED&&m->point_plan.duration_ms==m->trial_pending_ms&&
   m->trial_pending_ms>0&&m->trial_pending_ms<=1000&&isfinite(m->point_plan.delta)&&fabsf(m->point_plan.delta)<=.25f&&m->point_plan.delta!=0;
 return DM_HIGH_SPEED_ENABLED?m->trial_pending_ms==DM_HIGH_TRIAL_RUN_MS:(m->trial_pending_ms==250||m->trial_pending_ms==500);
}
bool DM_TrialIntentValid(const DM_Controller *m,uint32_t run){
 if(!m||!run)return false;
 if(m->trial_pending_ms==run&&pending_valid(m))return m->state==DM_DONE&&m->prepared&&m->mode_verified&&!m->mode_uncertain;
 if(m->trial_run_ms!=run||(!DM_Active(m)&&m->state!=DM_DONE))return false;
 if(m->point_active)return m->point_plan.duration_ms==run&&run<=1000;
 return DM_HIGH_SPEED_ENABLED?run==DM_HIGH_TRIAL_RUN_MS:(run==250||run==500);
}
bool DM_Arm(DM_Controller *m){if(!m||((RC_YAW_HIGH_SPEED_TRIAL||m->trial_pending_ms||m->point_pending)&&!pending_valid(m))||!config_ok(m)||(m->state!=DM_IDLE&&m->state!=DM_DONE))return false;m->armed=true;return true;}
static bool start_intent(DM_Controller *m,uint32_t now,bool leased){
 if(!m||!m->armed||((RC_YAW_HIGH_SPEED_TRIAL||m->trial_pending_ms||m->point_pending)&&!pending_valid(m))||!config_ok(m)||(m->state!=DM_IDLE&&m->state!=DM_DONE))return false;
 if(m->point_hold&&!leased){m->armed=false;return false;}
 begin(m,now,false);m->manual=leased;if(leased)m->manual_ms=now;m->intent_latched=true;return true;
}
bool DM_Start(DM_Controller *m,uint32_t now){return start_intent(m,now,false);}
bool DM_Prepare(DM_Controller *m,uint32_t now){if(!m||m->armed||!config_ok(m)||(m->state!=DM_IDLE&&m->state!=DM_DONE))return false;begin(m,now,true);return true;}
bool DM_SetManualTrial(DM_Controller *m,uint32_t run_ms,uint32_t now){
 if(!m||(DM_HIGH_SPEED_ENABLED?run_ms!=DM_HIGH_TRIAL_RUN_MS:(run_ms!=250u&&run_ms!=500u))||m->state!=DM_DONE||m->armed||m->fault!=DM_OK||
    !m->prepared||m->mode!=DM_NATIVE_MODE||!m->mode_verified||m->mode_uncertain||!m->have_feedback||
    m->feedback.status!=0||fabsf(m->feedback.velocity)>=.01f||(uint32_t)(now-m->last_rx)>=DM_FEEDBACK_MS)return false;
 m->trial_pending_ms=run_ms;m->point_pending=m->point_active=m->point_hold=m->point_arrived=false;m->point_plan=(YP_Plan){0};return true;
}
bool DM_SetPointTrial(DM_Controller *m,float delta,uint32_t now){
 YP_Plan plan;
 if(!RC_YAW_NATIVE_SPEED_SERVO||!DM_HIGH_SPEED_ENABLED||!isfinite(delta)||delta==0||fabsf(delta)>.25f||
    !YP_Create(&plan,delta,.5f,1.875f,20)||plan.duration_ms>1000||!DM_SetManualTrial(m,DM_HIGH_TRIAL_RUN_MS,now))return false;
 m->point_plan=plan;m->point_pending=true;m->trial_pending_ms=plan.duration_ms;return true;
}
bool DM_SetPointHold(DM_Controller *m,float delta,uint32_t now){
 if(!RC_YAW_HIGH_SPEED_OPERATION||!DM_SetPointTrial(m,delta,now))return false;
 m->point_hold=true;return true;
}
static bool trial_deadline(DM_Controller *m,uint32_t now){
 if(m->trial_window_active&&(uint32_t)(now-m->enabled_at)>=DM_TRIAL_ENABLE_MS){
  DM_Emergency(m,DM_STOP_TIMEOUT,now);return true;
 }
 return false;
}
#if DM_HIGH_SPEED_ENABLED
static bool high_trial_reference(DM_Controller *m,uint32_t now){
 float rate=m->native_accel*1000.0f/m->gear_ratio;
 if(!isfinite(rate)||rate<=0){DM_Emergency(m,DM_BAD_CONFIG,now);return false;}
 float T=ceilf(1875.0f*fabsf(m->config.velocity)/rate)*.001f;
 if(!isfinite(T)||T<=0||T>(float)DM_HIGH_TRIAL_RUN_MS*.001f){DM_Emergency(m,DM_BAD_CONFIG,now);return false;}
 float elapsed=(float)(uint32_t)(now-m->run_at)*.001f,u=fminf(1,elapsed/T),u2=u*u,u4=u2*u2;
 float integral=2.5f*u4-3.0f*u4*u+u4*u2;
 m->target_position=m->trial_origin+m->config.velocity*(T*integral+fmaxf(0,elapsed-T));
 m->command_velocity=m->config.velocity*DM_Smooth(u);m->target_at=now;return true;
}
#endif
static void trial_run_complete(DM_Controller *m,uint32_t now){
 if(m->trial_run_ms&&m->state==DM_RUNNING&&(uint32_t)(now-m->run_at)>=m->trial_run_ms){
  if(m->point_active){
   m->trial_dwell_complete=true;m->intent_latched=true;m->target_position=m->final_target=m->trial_origin+m->point_plan.delta;
   m->command_velocity=0;m->stop_started=now;m->stop_budget_ms=DM_SETTLE_MS+DM_START_MS;
   state(m,DM_SETTLING,now);return;
  }
#if DM_HIGH_SPEED_ENABLED
  if(!high_trial_reference(m,m->run_at+m->trial_run_ms))return;
#endif
  m->trial_dwell_complete=true;DM_Stop(m,now);
 }
}
static bool positive(float x,float max){return isfinite(x)&&x>0&&x<=max;}
static bool read_value(DM_Controller *m,uint8_t reg,uint32_t u){
 float v=number(u);switch(reg){
 case 0x0a:if(u<1||u>4)return false;m->mode=(uint8_t)u;m->candidate_mask=(uint8_t)(1u<<(u-1u));m->mode_uncertain=false;return true;
 case 0x14:m->gear_ratio=v;return isfinite(v)&&fabsf(v-10)<.01f;
 case 0:m->supply_uv=v;return isfinite(v)&&v>10&&v<=28;
 case 0x3c:m->supply_voltage=v;return isfinite(v)&&v>=fmaxf(20.0f,m->supply_uv+1)&&v<=28;
 case 0x15:m->limits.pmax=v;return isfinite(v)&&v>=3.14159f&&v<=100;
 case 0x16:m->limits.vmax=v;return positive(v,1000);
 case 0x17:m->limits.tmax=v;return isfinite(v)&&v>=.1f&&v<=20;
 case 3:m->current_limit=v;return positive(v,.98f);
 case 9:return true;
 case 0x19:m->native_speed_kp=v;return positive(v,1e6f);
 case 0x1a:m->native_speed_ki=v;return isfinite(v)&&v>=0&&v<=1e6f;
 case 0x1b:m->native_position_kp=v;return positive(v,1e6f);
 case 0x1c:m->native_position_ki=v;return isfinite(v)&&v>=0&&v<=1e6f;
 case 0x1f:m->native_damping=v;return isfinite(v)&&v>=1&&v<=30;
 case 0x20:m->native_filter_bw=v;return positive(v,500);
 case 4:m->native_accel=v;return positive(v,1000);
 case 5:m->native_decel=v;return isfinite(v)&&v<0&&v>=-1000;
 case 6:m->native_max_speed=v;return positive(v,1000);
 default:return false;
 }}
static bool plan_writes(DM_Controller *m){
 /* Generate by register so independent optional writes cannot shift values.
  * PID candidates are absolute RAM targets, never multiplied on preparation. */
 for(unsigned i=0;i<DM_WRITE_COUNT;i++){
  /* On a retry the discovery pass used this slot for the raw register. */
  uint32_t observed=m->wanted[i];
  switch(writes[i]){
 case 0x16:m->wanted[i]=bits(1);break;
 case 3:m->wanted[i]=bits(fminf(m->current_limit,m->config.current_fraction));break;
 case 9:m->wanted[i]=DM_TIMEOUT_COUNTS;break;
 case 4:m->wanted[i]=bits(DM_HIGH_SPEED_ENABLED?DM_NATIVE_ACCEL_SETTING:fminf(m->native_accel,DM_NATIVE_ACCEL_SETTING));break;
 case 5:m->wanted[i]=bits(DM_HIGH_SPEED_ENABLED?-DM_NATIVE_ACCEL_SETTING:-fminf(-m->native_decel,DM_NATIVE_ACCEL_SETTING));break;
 case 6:m->wanted[i]=bits(DM_HIGH_SPEED_ENABLED?DM_NATIVE_MAX_SPEED_SETTING:fminf(m->native_max_speed,DM_NATIVE_MAX_SPEED_SETTING));break;
#if RC_YAW_NATIVE_KI_TUNING
 case 0x1a:{float ki=(float)RC_YAW_NATIVE_KI_ASR;if(!isfinite(ki)||ki<0||ki>1e6f)return false;m->wanted[i]=bits(ki);break;}
#endif
#if RC_YAW_NATIVE_KP_TUNING
 case 0x19:{float kp=(float)RC_YAW_NATIVE_KP_ASR;if(!positive(kp,1e6f))return false;m->wanted[i]=bits(kp);break;}
#endif
#if RC_YAW_NATIVE_BW_TUNING
 case 0x20:{float bandwidth=(float)RC_YAW_NATIVE_BW_HZ;if(!isfinite(bandwidth)||bandwidth<=0||bandwidth>=500)return false;m->wanted[i]=bits(bandwidth);break;}
#endif
 case 0x0a:m->wanted[i]=DM_NATIVE_MODE;break;
 default:return false;
  }
  if(observed!=m->wanted[i])m->recheck_jog=false;
 }
 m->write_index=0;m->settle_tolerance=4*m->limits.pmax/65535.0f;
 return true;
}
static bool proof(DM_Controller *m,uint32_t now){
 if(!m->proof_tx||(uint32_t)(now-m->proof_after)==0)return false;
 if(m->feedback.status!=0||fabsf(m->feedback.velocity)>=.01f){m->zero_samples=0;return false;}
 if(m->zero_samples&&m->zero_at==now)return false;
 m->zero_at=now;if(m->zero_samples<2)m->zero_samples++;return m->zero_samples>=2;
}
static void parameter(DM_Controller *m,const DM_Frame *f,uint32_t now){
 if(!m->waiting||f->data[2]!=m->request_opcode||f->data[3]!=m->request_register)return;
 uint32_t u=get32(f->data+4);m->parameter_register=f->data[3];m->parameter_bits=u;m->parameter_at=now;m->waiting=false;
 if(m->phase==PH_READ){
  if(!read_value(m,m->request_register,u)){DM_Emergency(m,DM_BAD_PARAMETER,now);return;}
  if(m->recheck_jog){
   for(unsigned i=0;i<DM_WRITE_COUNT;i++)if(writes[i]==m->request_register)m->wanted[i]=u;
  }
  if(m->step==0)(void)disable(m,now);
  m->step++;
  if(m->step==sizeof reads){if(!plan_writes(m)){DM_Emergency(m,DM_BAD_CONFIG,now);return;}begin_proof(m,PH_PROVE_WRITE,now);}
 }else if(m->phase==PH_RECHECK){
  if(m->manual_cancel)return;
  if(!m->recheck_jog||u!=m->wanted[m->write_index]||!read_value(m,writes[m->write_index],u)){
   DM_Emergency(m,DM_BAD_PARAMETER,now);return;
  }
  /* No write or enable in this phase. Re-prove disabled before the
   * mandatory mode write, ACK, readback, disabled proof and zero prime. */
  if(++m->write_index==DM_WRITE_COUNT-1){
   m->recheck_jog=false;
   begin_proof(m,PH_PROVE_WRITE,now);
  }
 }else if(m->phase==PH_WRITE){
  if(m->manual_cancel)return;
  if(u!=m->wanted[m->write_index]){DM_Emergency(m,DM_BAD_PARAMETER,now);return;}
  m->write_ack=true;m->phase=PH_BACK;
 }else if(m->phase==PH_BACK){
  if(m->manual_cancel)return;
  if(!m->write_ack||u!=m->wanted[m->write_index]){DM_Emergency(m,DM_BAD_PARAMETER,now);return;}
  if(!read_value(m,writes[m->write_index],u)){DM_Emergency(m,DM_BAD_PARAMETER,now);return;}
  if(m->write_index==DM_WRITE_COUNT-1){m->mode_verified=true;m->mode_uncertain=false;begin_proof(m,PH_PROVE_MODE,now);}
  else {m->write_index++;begin_proof(m,PH_PROVE_WRITE,now);}
 }
}
static DM_Fault proof_timeout(const DM_Controller *m,uint32_t now){
 /* A recently received disabled-but-moving sample is not a lost CAN frame. */
 if(m->state==DM_WAIT_OFF&&m->have_feedback&&m->feedback.status==0&&
    (uint32_t)(now-m->last_rx)<DM_FEEDBACK_MS&&fabsf(m->feedback.velocity)>=.01f)return DM_OFF_MOVING;
 return DM_NO_FEEDBACK;
}
void DM_OnFrame(DM_Controller *m,const DM_Frame *f,uint32_t now){
 m->now=now;
 if(DM_Active(m)){
  if((uint32_t)(now-m->last_poll)>DM_MAX_GAP_MS){DM_Emergency(m,DM_LOOP_LATE,now);return;}
  if(trial_deadline(m,now))return;
  /* RX can advance prime/enable before Poll. Expired manual intent must be
   * cancelled first, including at the exact 150ms boundary. */
  if(m->manual&&!m->manual_cancel&&(m->state<=DM_RUNNING||m->state==DM_HOLDING||m->jog_hold||(m->point_hold&&m->state==DM_SETTLING))&&(uint32_t)(now-m->manual_ms)>=150u){
   DM_Stop(m,now);if(m->state==DM_FAULT)return;
  }
  trial_run_complete(m,now);
  if(m->waiting&&(uint32_t)(now-m->request_at)>=DM_PARAM_MS){DM_Emergency(m,DM_PARAMETER_TIMEOUT,now);return;}
  if((m->state==DM_WAIT_DISABLED||m->state==DM_WAIT_PRIMED||m->state==DM_WAIT_ENABLED||m->state==DM_WAIT_OFF)&&(uint32_t)(now-m->state_at)>=DM_START_MS){DM_Emergency(m,proof_timeout(m,now),now);return;}
  if(((m->state>=DM_RUNNING&&m->state<=DM_SETTLING)||m->state==DM_HOLDING)&&(!m->have_feedback||(uint32_t)(now-m->last_rx)>=DM_FEEDBACK_MS)){DM_Emergency(m,DM_NO_FEEDBACK,now);return;}
 }
 if(DM_IsParameterReply(m,f)){if(m->state==DM_PRECHECK)parameter(m,f,now);return;}
 if(m->state==DM_IDLE)return;
 DM_Feedback fb;if(!DM_DecodeFeedback(f,m->config.motor_id,m->config.master_id,m->limits,&fb))return;
 m->feedback=fb;m->have_feedback=true;m->last_rx=now;
 if(m->state==DM_DONE){if(m->have_position)m->post_disable_error=m->final_target-fb.position;return;}
 if(m->state==DM_FAULT){if(fb.status==0&&fabsf(fb.velocity)<.01f)m->trial_window_active=false;return;}
 if(fb.status>1){DM_Emergency(m,DM_MOTOR_ERROR,now);return;}
 if(fb.mos_c>=65||fb.rotor_c>=65){DM_Emergency(m,DM_TOO_HOT,now);return;}
 if(fabsf(fb.velocity)>DM_RAW_SPEED_LIMIT_RAD_S){DM_Emergency(m,DM_TOO_FAST,now);return;}
 if(fabsf(fb.torque)>DM_TORQUE_LIMIT_NM){DM_Emergency(m,DM_OVER_TORQUE,now);return;}
 if((m->trial_run_ms||(RC_YAW_COMMISSIONING&&RC_YAW_HIGH_SPEED_OPERATION))&&m->prime_sent&&fabsf(fb.position-m->trial_origin)>DM_TRIAL_TRAVEL_RAD){DM_Emergency(m,DM_TOO_FAR,now);return;}
 if(m->state==DM_PRECHECK){if(fb.status!=0)DM_Emergency(m,DM_MOTOR_ERROR,now);return;}
 if(m->state==DM_WAIT_DISABLED||m->state==DM_WAIT_OFF){
  if(!proof(m,now))return;
  if(m->state==DM_WAIT_OFF||m->manual_cancel){finish_disabled(m,now);return;}
  if(m->phase==PH_PROVE_WRITE){
   m->phase=m->recheck_jog?PH_RECHECK:PH_WRITE;m->write_ack=false;state(m,DM_PRECHECK,now);
  }
  else {m->prepared=true;if(m->prepare_only){finish_disabled(m,now);return;}
   if(fabsf(fb.position)+DM_PMAX_MARGIN_RAD>=m->limits.pmax){DM_Emergency(m,DM_BAD_PARAMETER,now);return;}
   if(m->point_active&&fabsf(fb.position+m->point_plan.delta)+DM_PMAX_MARGIN_RAD>=m->limits.pmax){DM_Emergency(m,DM_TOO_FAR,now);return;}
   m->target_position=m->final_target=fb.position;
   if(m->point_active)m->final_target=fb.position+m->point_plan.delta;
   if(m->trial_run_ms||(RC_YAW_COMMISSIONING&&RC_YAW_HIGH_SPEED_OPERATION))m->trial_origin=fb.position;
   m->prime_at=now;m->prime_sent=false;state(m,DM_WAIT_PRIMED,now);
   if(position_frame(m,m->target_position,.01f,now))m->prime_sent=true;}
  return;
 }
 if(m->state==DM_WAIT_PRIMED){
  if(fb.status!=0){DM_Emergency(m,DM_MOTOR_ERROR,now);return;}
  if(m->prime_sent&&(uint32_t)(now-m->prime_at)>0&&fabsf(fb.velocity)<.01f&&fabsf(fb.position-m->target_position)<=m->settle_tolerance){
   if(m->manual_cancel){begin_proof(m,PH_OFF,now);return;}
   state(m,DM_WAIT_ENABLED,now);(void)enable(m,now);}
  return;
 }
 if(m->state==DM_WAIT_ENABLED){
  if(fb.status==1&&(uint32_t)(now-m->enabled_at)>0){
   if(fabsf(fb.velocity)>=.01f||fabsf(fb.position-m->target_position)>m->settle_tolerance){DM_Emergency(m,DM_TRACKING,now);return;}
   m->run_at=m->target_at=now;m->have_position=true;m->previous_position=fb.position;m->command_velocity=0;state(m,DM_RUNNING,now);}
  return;
 }
 if(fb.status!=1){DM_Emergency(m,DM_MOTOR_ERROR,now);return;}
 if(m->have_position){float delta=fb.position-m->previous_position;if(delta>3.1415927f)delta-=6.2831853f;if(delta<-3.1415927f)delta+=6.2831853f;
  if(fabsf(delta)>.25f){DM_Emergency(m,DM_SENSOR_JUMP,now);return;}m->travel+=fabsf(delta);
  if(!m->manual&&m->travel>2){DM_Emergency(m,DM_TOO_FAR,now);return;}}
 m->previous_position=fb.position;m->have_position=true;
 if(DM_UsesPositionTarget(m)&&fabsf(m->target_position-fb.position)>DM_TRACK_RAD){DM_Emergency(m,DM_TRACKING,now);return;}
 if(m->state==DM_SETTLING||m->state==DM_HOLDING){
#if RC_YAW_NATIVE_SPEED_SERVO
  /* The position band requests zero through the same acceleration bound.
   * Stable proof begins only after the transmitted command has reached zero. */
  if(fabsf(m->servo_velocity)>1e-6f){m->stable=false;m->point_arrived=false;return;}
#endif
  if(fabsf(fb.velocity)>=.01f||(DM_UsesPositionTarget(m)&&fabsf(m->final_target-fb.position)>m->settle_tolerance)){m->stable=false;m->point_arrived=false;}
  else if(!m->stable){m->stable=true;m->stable_at=now;}
  else if((uint32_t)(now-m->stable_at)>=DM_STABLE_MS){
   m->pre_disable_error=m->final_target-fb.position;
   if(m->jog_hold){
    /* Capture once, after the smooth ramp and a full stable interval.
     * Reacquiring stability after a disturbance must not move the target. */
    if(m->state!=DM_HOLDING){
     m->target_position=m->final_target=fb.position;m->target_at=now;
     state(m,DM_HOLDING,now);
    }
    m->point_arrived=true;
   }else if(m->point_active&&m->point_hold){if(m->state!=DM_HOLDING)state(m,DM_HOLDING,now);m->point_arrived=true;}
   else begin_proof(m,PH_OFF,now);
  }
 }
}
void DM_Stop(DM_Controller *m,uint32_t now){
 m->jog_hold=false;m->linked_reversal=false;m->now=now;m->intent_latched=true;
 if(m->state==DM_HOLDING||(m->point_hold&&m->state==DM_SETTLING)){m->point_arrived=false;m->manual_cancel=true;m->pre_disable_error=m->final_target-m->feedback.position;begin_proof(m,PH_OFF,now);return;}
 if(m->state==DM_RUNNING){
  if(DM_HIGH_SPEED_ENABLED&&m->trial_run_ms&&!m->trial_dwell_complete){DM_Emergency(m,DM_EMERGENCY,now);return;}
  float decel=-m->native_decel*1000/m->gear_ratio;
  float duration=ceilf(1875*fabsf(m->command_velocity)/decel);
  if(!positive(decel,1e6f)||!isfinite(duration)||duration>2000){DM_Emergency(m,DM_STOP_TIMEOUT,now);return;}
  m->stop_duration_ms=(uint32_t)fmaxf(100,duration);m->stop_budget_ms=m->stop_duration_ms+DM_SETTLE_MS+DM_START_MS;
  m->stop_started=now;m->stop_velocity=m->command_velocity;m->stop_start_position=m->target_position;
  m->final_target=m->target_position+m->stop_velocity*(float)m->stop_duration_ms*.0005f;
  if(fabsf(m->final_target)>=m->limits.pmax-DM_PMAX_MARGIN_RAD){DM_Emergency(m,DM_TOO_FAR,now);return;}
  state(m,DM_STOPPING,now);
 }else if(m->state>=DM_PRECHECK&&m->state<=DM_WAIT_ENABLED){(void)DM_CancelManual(m,now);}
}
bool DM_CancelManual(DM_Controller *m,uint32_t now){
 if(!m||!DM_Active(m))return false;
 m->manual_cancel=true;m->manual_velocity=0;m->intent_latched=true;
 if(m->state==DM_RUNNING||m->state==DM_HOLDING||(m->point_hold&&m->state==DM_SETTLING)){DM_Stop(m,now);return true;}
 if(m->state==DM_STOPPING||m->state==DM_SETTLING||m->state==DM_WAIT_OFF)return true;
 m->waiting=false;
 if(limits_ok(m->limits)){begin_proof(m,PH_OFF,now);return true;}
 /* Before mapping is known, finish read-only discovery so disabled feedback
  * can be interpreted. Every write and enable remains forbidden. */
 m->phase=PH_READ;state(m,DM_PRECHECK,now);return true;
}
bool DM_ReleaseJog(DM_Controller *m,uint32_t now){
 if(m->jog_hold)return true; /* PV consumes a proved stop with another zero. */
 if(!RC_YAW_HIGH_SPEED_OPERATION||!RC_YAW_TELEOP_VELOCITY||RC_YAW_HIGH_SPEED_TRIAL||
    RC_YAW_COMMISSIONING||!m->manual||m->manual_cancel||m->state!=DM_RUNNING||
    m->point_active||m->trial_run_ms||(uint32_t)(now-m->manual_ms)>=150u)
  return DM_ManualJog(m,0,now);
 DM_Stop(m,now);
 m->jog_hold=m->state==DM_STOPPING;
 return m->jog_hold;
}
void DM_RenewJogHold(DM_Controller *m,uint32_t now){
 if(m->jog_hold&&!m->manual_cancel&&(uint32_t)(now-m->manual_ms)<150u)m->manual_ms=now;
}
bool DM_JogSettled(const DM_Controller *m,uint32_t now){
 if(!m->jog_hold||m->state!=DM_HOLDING||!m->point_arrived||
    !m->have_feedback||m->feedback.status!=1||!(fabsf(m->feedback.velocity)<.01f)||
    (uint32_t)(now-m->last_rx)>=DM_FEEDBACK_MS)return false;
#if DM_LINKED_JOG
 /* A disturbance can invalidate a proof while waiting for the next slot.
  * Gate both the port's stopped bit and the final resume with the same data. */
 return m->manual&&!m->manual_cancel&&!m->point_active&&!m->trial_run_ms&&
  m->mode_verified&&!m->mode_uncertain&&m->mode==DM_NATIVE_MODE&&
  (uint32_t)(now-m->last_rx)<=DM_MAX_GAP_MS&&(uint32_t)(now-m->manual_ms)<150u&&
  fabsf(m->servo_velocity)<=1e-6f&&
  fabsf(m->final_target-m->feedback.position)<=m->settle_tolerance;
#else
 return true;
#endif
}
/* The linked keyboard holds J at 650 effort units. A confirmed reversal
 * loses at least 100 ms to braking and 200 ms to stationary proof. Keep both.
 * Use a short S-curve only for a fresh opposite edge. No extra travel or
 * replay is ever scheduled after release. */
#if DM_LINKED_JOG
/* Symmetric S-curve. Acceleration ramps for 59 ms, is constant for 34 ms,
 * then ramps down for 59 ms. At 0.065 rad/s: 0.699 rad/s^2, 11.85 rad/s^3.
 * Evaluate from absolute elapsed time so skipped samples cannot add travel. */
static float reversal_area(uint32_t ms,float *fraction){
 const float rise=59.f,span=93.f,end=span+rise;
 float t=(float)ms;
 if(t<rise){
  *fraction=t*t/(2.f*rise*span);
  return t*(*fraction)/3.f;
 }
 if(t<=span){
  float x=t-.5f*rise;
  *fraction=x/span;
  return (.5f*x*x+rise*rise/24.f)/span;
 }
 float r=fmaxf(0.f,end-t);
 float tail=r*r/(2.f*rise*span);
 *fraction=1.f-tail;
 return t-.5f*end+r*tail/3.f;
}
static bool linked_reverse(const DM_Controller *m,float v,uint32_t now){
 return (uint32_t)(now-m->state_at)<80u&&
  m->manual_velocity*v<0&&fabsf(fabsf(m->manual_velocity)-.065f)<1e-6f&&
  fabsf(fabsf(v)-.065f)<1e-6f;
}
#endif
/* UBH may issue a new, opposite command after cancelling precheck. Never
 * cache approval: read the entire driver again. Only an exact match of
 * every planned register can select a second read-only verification pass. */
bool DM_RetryLinkedJog(DM_Controller *m,float velocity,uint32_t now){
#if DM_LINKED_JOG
 bool retry=m&&m->state==DM_DONE&&m->manual&&m->manual_cancel&&!m->have_position&&
  !m->point_pending&&!m->trial_pending_ms&&m->have_feedback&&m->fault==DM_OK&&
  m->feedback.status==0&&fabsf(m->feedback.velocity)<.01f&&
  (uint32_t)(now-m->last_rx)<DM_FEEDBACK_MS&&(uint32_t)(now-m->state_at)<150u&&
  m->config.velocity*velocity<0&&fabsf(fabsf(m->config.velocity)-.065f)<1e-6f&&
  fabsf(fabsf(velocity)-.065f)<1e-6f;
 bool ok=DM_ManualJog(m,velocity,now);
 if(ok&&retry&&m->state==DM_PRECHECK&&m->phase==PH_READ&&!m->step)m->recheck_jog=true;
 return ok;
#else
 return DM_ManualJog(m,velocity,now);
#endif
}
bool DM_ManualJog(DM_Controller *m,float velocity,uint32_t now){
 if(!m||!isfinite(velocity)||fabsf(velocity)>DM_COMMAND_LIMIT_RAD_S)return false;
 if(velocity==0){if(m->state==DM_DONE){m->intent_latched=false;m->manual_velocity=0;return true;}
  if(m->state==DM_IDLE)return true;
  if(m->state<=DM_WAIT_ENABLED)return DM_CancelManual(m,now);
  DM_Stop(m,now);return true;}
 if(m->jog_hold&&m->state==DM_HOLDING){
  if(m->manual_cancel||!m->have_feedback||m->feedback.status!=1||
     (uint32_t)(now-m->last_rx)>=DM_FEEDBACK_MS||(uint32_t)(now-m->manual_ms)>=150u)return false;
#if DM_LINKED_JOG
  if(!DM_JogSettled(m,now))return false;
  m->linked_reversal=linked_reverse(m,velocity,now);
  m->lag_trim=0;m->lag_debt=0;m->lag_active=false;
#endif
  /* Resume from the measured angle without disabling or replaying old speed. */
  m->jog_hold=m->point_arrived=m->intent_latched=false;
  m->config.velocity=m->manual_velocity=velocity;
  m->target_position=m->final_target=m->feedback.position;
  m->remote_filter=(VR_State){0};m->command_velocity=0;
  m->run_at=m->target_at=m->manual_ms=now;
  state(m,DM_RUNNING,now);return true;
 }
 if(m->intent_latched&&m->state>=DM_STOPPING&&m->state<=DM_DONE&&!(m->point_hold&&m->state==DM_SETTLING))return true;
 if(m->state==DM_FAULT)return false;
#if RC_YAW_HIGH_SPEED_OPERATION
 if(m->manual&&DM_Active(m)&&!m->trial_run_ms&&velocity*m->config.velocity<0){DM_Stop(m,now);return false;}
#endif
 if(DM_HIGH_SPEED_ENABLED&&m->trial_run_ms&&m->manual&&DM_Active(m)&&fabsf(velocity-m->config.velocity)>1e-6f){DM_Emergency(m,DM_BAD_CONFIG,now);return false;}
 if(m->manual_cancel&&DM_Active(m))return false;
 if(m->manual&&DM_Active(m)&&(uint32_t)(now-m->manual_ms)>=150){DM_Stop(m,now);return false;}
 if(m->state==DM_IDLE||m->state==DM_DONE){
  if(m->point_pending&&((velocity>0)!=(m->point_plan.delta>0)||fabsf(velocity)!=.5f))return false;
  m->config.velocity=velocity;if(!DM_Arm(m)||!start_intent(m,now,true))return false;}
 if(!m->manual||(m->state>DM_RUNNING&&m->state!=DM_HOLDING&&!(m->point_hold&&m->state==DM_SETTLING)))return false;
#if DM_LINKED_JOG
 if(velocity!=m->config.velocity)m->linked_reversal=false;
#endif
 m->manual_velocity=velocity;m->manual_ms=now;return true;
}
#if DM_LINKED_JOG
/* The native speed loop can accumulate torque as the rotor lags, then
 * break away in a few 10 ms frames. Reduce only a running EN1 0.065 jog.
 * Keep the planner and the position safety envelope conservative. Neither
 * the feedback values nor any of the protection comparisons are filtered. */
static float damp_linked_lag(DM_Controller *m,float next,uint32_t now){
 const float sign=next<0?-1.f:1.f;
 const float nominal=fabsf(next);
 uint32_t dt=now-m->target_at;
 if(m->manual_cancel||m->point_active||m->jog_hold||!m->have_feedback||
    m->feedback.status!=1||m->manual_velocity!=m->config.velocity||
    fabsf(m->manual_velocity-sign*.065f)>=1e-6f||nominal<.045f||
    dt>DM_MAX_GAP_MS){
  m->lag_trim=0;m->lag_active=false;m->lag_debt=0;return next;
 }
 float torque=sign*m->feedback.torque;
 float speed=sign*m->feedback.velocity;
 float command=sign*m->command_velocity;
 /* A 250 ms refractory period missed another rise just 110 ms after
  * the preceding one. Integrate submitted relief instead. rad/s * ms
  * is mrad. Charge the previous interval, never a future sample.
  * Reserve headroom for the exit slew. A non-triggering interval
  * replenishes at 0.65 mrad/s, without saving up any extra credit. */
 m->lag_debt=fmaxf(0.f,m->lag_debt+(m->lag_trim-.00065f)*(float)dt);
 bool fresh=(uint32_t)(now-m->last_rx)<=15u;
 bool lag=fresh&&speed>.003f&&speed<command-.012f&&torque>=(sign>0?.105f:.14f);
 if(!m->lag_active&&lag&&m->lag_debt<.44f){
  m->lag_active=true;m->lag_at=now;
 }
 bool reduce=m->lag_active&&fresh&&m->lag_debt<.54f&&
             ((uint32_t)(now-m->lag_at)<20u||lag||
              (torque>=.185f&&speed>0&&speed<nominal));
 if(!reduce)m->lag_active=false;
 float trim=reduce?fminf(.010f,m->lag_trim+.00045f*dt):fmaxf(0,m->lag_trim-.00020f*dt);
 if(m->lag_trim>0&&trim<m->lag_trim)
  trim=fmaxf(trim,fminf(m->lag_trim,nominal-command-.000699f*dt));
 m->lag_trim=trim;
 return sign*(nominal-trim);
}
#endif
void DM_Poll(DM_Controller *m,uint32_t now){
 m->now=now;
 if(m->state==DM_IDLE||m->state==DM_DONE){m->last_poll=now;return;}
 if(m->state==DM_FAULT){if((uint32_t)(now-m->last_tx)>=20)(void)disable(m,now);m->last_poll=now;return;}
 if((uint32_t)(now-m->last_poll)>DM_MAX_GAP_MS){DM_Emergency(m,DM_LOOP_LATE,now);return;}m->last_poll=now;
 if(trial_deadline(m,now))return;
 if(m->manual&&!m->manual_cancel&&(m->state<=DM_RUNNING||m->state==DM_HOLDING||m->jog_hold||(m->point_hold&&m->state==DM_SETTLING))&&(uint32_t)(now-m->manual_ms)>=150)DM_Stop(m,now);
 if(m->state==DM_FAULT)return;
 trial_run_complete(m,now);
 if(m->state<=DM_WAIT_ENABLED&&(uint32_t)(now-m->run_at)>=2000){DM_Emergency(m,DM_PARAMETER_TIMEOUT,now);return;}
 if(m->waiting){if((uint32_t)(now-m->request_at)>=DM_PARAM_MS)DM_Emergency(m,DM_PARAMETER_TIMEOUT,now);return;}
 if(m->state==DM_PRECHECK){
  if(m->phase==PH_READ){if(m->step<sizeof reads)(void)request(m,0x33,reads[m->step],0,now);}
  else if(m->phase==PH_WRITE){if(m->manual_cancel){begin_proof(m,PH_OFF,now);return;}(void)request(m,0x55,writes[m->write_index],m->wanted[m->write_index],now);}
  else if(m->phase==PH_BACK||m->phase==PH_RECHECK)(void)request(m,0x33,writes[m->write_index],0,now);
  return;
 }
 if(m->state==DM_WAIT_DISABLED||m->state==DM_WAIT_PRIMED||m->state==DM_WAIT_ENABLED||m->state==DM_WAIT_OFF){
  if((uint32_t)(now-m->state_at)>=DM_START_MS){DM_Emergency(m,proof_timeout(m,now),now);return;}
  if(m->state==DM_WAIT_DISABLED||m->state==DM_WAIT_OFF){if((uint32_t)(now-m->last_tx)>=20)(void)disable(m,now);}
  else if((uint32_t)(now-m->last_tx)>=DM_PERIOD_MS){if(position_frame(m,m->target_position,.01f,now))m->prime_sent=true;}
  return;
 }
 if(!m->have_feedback||(uint32_t)(now-m->last_rx)>=DM_FEEDBACK_MS){DM_Emergency(m,DM_NO_FEEDBACK,now);return;}
 if((m->state==DM_STOPPING||m->state==DM_SETTLING)&&(uint32_t)(now-m->stop_started)>=m->stop_budget_ms){DM_Emergency(m,DM_STOP_TIMEOUT,now);return;}
 if((uint32_t)(now-m->last_tx)<DM_PERIOD_MS)return;
 if(m->state==DM_RUNNING){
#if DM_HIGH_SPEED_ENABLED
 if(m->trial_run_ms){
  if(m->point_active){YP_Sample sample;if(!YP_Evaluate(&m->point_plan,now-m->run_at,&sample)){DM_Emergency(m,DM_BAD_CONFIG,now);return;}
   m->target_position=m->trial_origin+sample.position;m->command_velocity=sample.velocity;m->target_at=now;
  }else if(!high_trial_reference(m,now))return;
  if(fabsf(m->target_position)>=m->limits.pmax-DM_PMAX_MARGIN_RAD){DM_Emergency(m,DM_TOO_FAR,now);return;}
  (void)position_frame(m,m->target_position,fabsf(m->command_velocity),now);
  return;
 }
#endif
  float goal=m->manual?m->manual_velocity:DM_ProfileVelocity(now-m->run_at,m->config.velocity);float cap=speed_cap(m);goal=fmaxf(-cap,fminf(cap,goal));
  if(!m->manual&&(uint32_t)(now-m->run_at)>=2u*DM_RAMP_MS+DM_HOLD_MS){DM_Stop(m,now);return;}
  float bound=m->limits.pmax-DM_PMAX_MARGIN_RAD;
  if((goal>0&&fmaxf(m->target_position,m->feedback.position)>=bound)||(goal<0&&fminf(m->target_position,m->feedback.position)<=-bound)){DM_Stop(m,now);return;}
  float elapsed=(float)(uint32_t)(now-m->target_at)*.001f;
  float next;
#if RC_YAW_HIGH_SPEED_OPERATION
  if(m->manual&&!m->trial_run_ms){VR_Output ref;
#if DM_LINKED_JOG
   if(goal!=m->config.velocity)m->linked_reversal=false;
   if(m->linked_reversal){
    float fraction;
    float before=reversal_area(m->target_at-m->run_at,&fraction);
    uint32_t age=now-m->run_at;
    float after=reversal_area(age,&fraction);
    m->target_position+=.001f*goal*(after-before);
    /* A 10 ms held speed otherwise lags the integrated reference by
     * about 5 ms. Only the speed sample is advanced, never the integral,
     * start gate, brake or proof. Leave the initial rest sample at zero.
     * With 4 ms lead, (10+4)^2 < 2*10^2, so the first discrete jerk
     * remains below the ramp limit even after a full 10 ms first step. */
    if(fraction>=1.f)m->linked_reversal=false;
    else if(RC_YAW_NATIVE_SPEED_SERVO&&age&&DM_PERIOD_MS==10u)(void)reversal_area(age+4u,&fraction);
    next=goal*fraction;
    m->remote_filter=(VR_State){next,next,next};
   }else
#endif
   {
    if(!VR_Advance(&m->remote_filter,goal,now-m->target_at,.08f,&ref)){DM_Emergency(m,DM_BAD_CONFIG,now);return;}
    m->target_position+=ref.displacement;next=ref.velocity;
   }
#if DM_LINKED_JOG
   next=damp_linked_lag(m,next,now);
#endif
  }else
#endif
  {float rate=(fabsf(goal)>fabsf(m->command_velocity)?m->native_accel:-m->native_decel)*1000/m->gear_ratio;
   next=m->command_velocity+fmaxf(-rate*elapsed,fminf(rate*elapsed,goal-m->command_velocity));
   m->target_position+=.5f*(m->command_velocity+next)*elapsed;}
  m->target_at=now;m->command_velocity=next;
  (void)position_frame(m,m->target_position,fmaxf(.01f,fabsf(next)),now);
 }else if(m->state==DM_STOPPING){
  float u=fminf(1,(float)(uint32_t)(now-m->stop_started)/(float)m->stop_duration_ms);
  float u2=u*u,u4=u2*u2;float integral=u-2.5f*u4+3*u4*u-u4*u2;
  m->target_position=m->stop_start_position+m->stop_velocity*(float)m->stop_duration_ms*.001f*integral;
  m->command_velocity=m->stop_velocity*(1-DM_Smooth(u));m->target_at=now;
  if(u>=1){m->target_position=m->final_target;m->command_velocity=0;state(m,DM_SETTLING,now);}
  (void)position_frame(m,m->target_position,fmaxf(.01f,fabsf(m->command_velocity)),now);
 }else if(m->state==DM_SETTLING||m->state==DM_HOLDING)(void)position_frame(m,m->final_target,.02f,now);
}
bool DM_Reset(DM_Controller *m){
 if(!m||(m->state!=DM_DONE&&m->state!=DM_FAULT))return false;
 if(m->state==DM_FAULT&&((uint32_t)(m->now-m->state_at)<300||(m->have_feedback&&(uint32_t)(m->now-m->last_rx)<DM_FEEDBACK_MS&&(m->feedback.status!=0||fabsf(m->feedback.velocity)>=.01f))))return false;
 DM_Config c=m->config;DM_Send send=m->send;void *user=m->user;DM_Init(m,c,send,user);return true;
}
const char *DM_StateName(DM_State s){static const char *const n[]={"IDLE","PRECHECK","WAIT_DISABLED","WAIT_PRIMED","WAIT_ENABLED","RUNNING","STOPPING","SETTLING","WAIT_OFF","DONE","FAULT","HOLDING"};return (unsigned)s<sizeof n/sizeof n[0]?n[s]:"INVALID";}
const char *DM_FaultName(DM_Fault f){static const char *const n[]={"NONE","BAD_CONFIG","PARAMETER_TIMEOUT","BAD_PARAMETER","NO_FEEDBACK","MOTOR_ERROR","TOO_FAST","TOO_FAR","TOO_HOT","LOOP_LATE","TX_ERROR","EMERGENCY","SENSOR_JUMP","STOP_TIMEOUT","TRACKING","OVER_TORQUE","OFF_MOVING"};return (unsigned)f<sizeof n/sizeof n[0]?n[f]:"INVALID";}

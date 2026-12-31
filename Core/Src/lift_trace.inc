/* Included in mechanism_port.c. All calls run on the CAN2 owner's foreground
 * thread. Never probe at boot, during settings traffic, or with an axis prepared.
 * Read the ring via SWD only after stopping. No streaming on the control link. */
#define LT_CAPACITY 2048u
typedef struct {
 uint32_t at;
 uint16_t age;
 uint8_t owner,dlc,data[8];
} LT_Sample;
_Static_assert(sizeof(LT_Sample)==16 && sizeof(LT_Info)==64,"trace dump layout");
enum {LT_END=1, LT_CLOSE, LT_POST, LT_BUS, LT_CONFLICT, LT_TIMEOUT, LT_LINK,
      LT_LIMIT, LT_TARGET, LT_LATE};
static struct {
 LT_Info meta;
 LT_Sample samples[LT_CAPACITY];
 uint32_t last_poll,last_request,due_at;
 uint8_t waiting,due_code;
 bool sent;
} lt;
/* Cold chassis-only observation. A free CAN mailbox is not proof of a
 * complete request/response exchange. Wait for matching RX and keep a gap
 * after the last CAN2 activity. Never put motion, stop or enable in this queue. */
static bool lt_activity,lt_deferred;
static uint32_t lt_activity_at,lt_deferred_at;
static void lt_mark(uint32_t now){lt_activity_at=now;lt_activity=true;}
static bool lt_is_chassis(void){
 return !step_prepared&&!step_enabling&&!step_stopping&&!step_moving&&!parallel_monitor&&
        !calibration_active&&!servo_started&&yaw.state==DM_IDLE&&!DM_Active(&yaw);
}
static bool lt_free(uint32_t now){
 if(!can2_ready||can2_fault||(lt_activity&&(int32_t)(now-lt_activity_at)<2)||
   HAL_CAN_GetTxMailboxesFreeLevel(&mechanism_can2)!=3u||
   HAL_CAN_GetRxFifoFillLevel(&mechanism_can2,CAN_RX_FIFO0)||
   pid_waiting||pid_write_waiting||mode_waiting||yaw_read_waiting||
   (yaw_probe_waiting&&now-yaw_probe_tx<100u)||
   (current_waiting&&now-current_request<100u))return false;
 for(unsigned i=0;i<2;i++)if((status_waiting[i]&&now-status_request[i]<100u)||
                            (speed_waiting[i]&&now-speed_request[i]<100u)||
                            (pos_waiting[i]&&now-pos_request[i]<100u))return false;
 return !lt.waiting;
}
static void lt_drain(uint32_t now){
 if(!lt_deferred)return;
 if(!lt_is_chassis()||now-lt_deferred_at>=25u||mode_waiting||pid_waiting||pid_write_waiting||
    (int32_t)(pid_proof_until-now)>0||!can2_ready||can2_fault){lt_deferred=false;return;}
 if(!lt_free(now))return;
 unsigned slot=diag_query_slot%5u;
 unsigned axis=slot==4?1u:slot>>1u;
 uint8_t code=slot==4?0x27:((slot&1u)?0x36:0x35);
 if(step_addressed(axis)&&step_query(axis,code,now)){
  diag_query_slot++;lt_deferred=false;
 }
}
static void lt_finish(uint32_t now,unsigned why){
 if(!lt.meta.active)return;
 lt.meta.end=now;lt.meta.active=0;lt.meta.reason=why;
 if(why>=LT_BUS)lt.meta.trip_at=now;
 lt.waiting=0;lt.sent=false;
}
static void lt_bus(uint32_t now){
 if(!can2_ready)return;
 uint32_t e=mechanism_can2.Instance->ESR;
 if(!e)return;
 if(!lt.meta.esr){lt.meta.esr=e;lt.meta.esr_at=now;}
 uint32_t r=e>>24,t=(e>>16)&255u;
 if(r>lt.meta.peak_rec)lt.meta.peak_rec=r;
 if(t>lt.meta.peak_tec)lt.meta.peak_tec=t;
 lt_finish(now,LT_BUS);
}
static bool lt_idle(uint32_t now){
 return can2_ready&&step_addressed(0)&&!MP_Fault()&&!MP_Busy()&&!parallel_monitor&&
        !step_moving&&!step_prepared&&!step_stopping&&!step_enabling&&!servo_started&&
        !step_command_rpm10[0]&&!step_command_rpm10[1]&&!DM_Active(&yaw)&&
        yaw.state==DM_IDLE&&!yaw.have_feedback&&(int32_t)(pid_proof_until-now)<=0;
}
bool MP_LiftTraceStart(uint32_t now){
 lt_bus(now);
 if(lt.meta.esr||lt.meta.active||lt.meta.trigger||lt.meta.reason>=LT_BUS||
    !lt_idle(now)||!MP_ChassisStill(now)||CanBridge_WheelTimeoutMask()||
    CanBridge_RecentWheelMask(now)||CanBridge_BrakingWheelMask(now)||
    moving_samples||diag_speed_valid!=3u||diag_pos_valid!=3u)return false;
 for(unsigned i=0;i<2;i++)if(diag_speed_rpm10[i]||diag_pos_mag[i]||
    now-diag_speed_at[i]>=380u||now-diag_pos_at[i]>=380u)return false;
 uint32_t id=lt.meta.id+1u;
 lt.meta=(LT_Info){.magic=0x4c540003u,.id=id,.start=now,.active=1};
 lt.last_poll=lt.last_request=now;lt.due_at=now;lt.due_code=lt.waiting=0;lt.sent=false;
 return true;
}
void MP_LiftTraceEnd(uint32_t now){lt_finish(now,LT_END);}
void MP_LiftTracePoll(uint32_t now){
 lt_bus(now);
 if(lt.meta.active&&now-lt.last_poll>=300u)lt_finish(now,LT_LINK);
 lt.last_poll=now;
}
bool MP_LiftTraceUnsafe(void){
 /* Capture may still be idle. Checking a launch must not renew last_poll. */
 lt_bus(HAL_GetTick());
 return lt.meta.esr||lt.meta.reason>=LT_BUS;
}
const LT_Info *MP_LiftTraceInfo(void){return &lt.meta;}
/* One supplemental single frame per matched ordinary 35/36 sample, at most.
 * This cannot accelerate the original poll schedule or produce free-running
 * traffic. The first read after lift speed is its fine absolute encoder. */
static void lt_schedule(uint8_t opcode,uint32_t now){
 if(!lt.meta.active)return;
 if(lt.due_code){lt_finish(now,LT_LATE);return;}
 lt.due_code=opcode;lt.due_at=now;
}
static void lt_store(const CanFrame_t *f,uint32_t requested,uint32_t now){
 if(!lt.meta.active)return;
 LT_Sample *x=&lt.samples[lt.meta.total%LT_CAPACITY];
 *x=(LT_Sample){.at=now,.age=(uint16_t)(now-requested),.owner=(uint8_t)(f->id>>8),.dlc=f->dlc};
 memcpy(x->data,f->data,f->dlc);lt.meta.total++;
}
static void lt_speed(const CanFrame_t *f,uint32_t requested,uint32_t now,int16_t rpm10){
 if(!lt.meta.active)return;
 lt_store(f,requested,now);
 lt_schedule(f->id==((uint32_t)step_id[0]<<8)?0x31:0x34,now);
 if(rpm10&&!lt.meta.trigger){lt.meta.trigger=lt.meta.total;lt.meta.trigger_at=now;}
}
static void lt_tx(unsigned axis,uint8_t command){
 if(lt.meta.active&&axis==0&&lt.waiting==command)lt.sent=true;
}
static void lt_receive(const CanFrame_t *f,uint32_t now){
 if(!lt.meta.active||!lt.waiting||!lt.sent||!f->ext||f->rtr||
    f->id!=((uint32_t)step_id[0]<<8)||!f->dlc||f->data[0]!=lt.waiting||
    now-lt.last_request>=20u)return;
 bool wide=lt.waiting==0x34||lt.waiting==0x37;
 if(f->dlc!=(wide?7:4)||f->data[f->dlc-1]!=0x6b||(wide&&f->data[1]>1))return;
 lt_store(f,lt.last_request,now);lt.meta.received++;lt.waiting=0;lt.sent=false;
 if(f->data[0]==0x34&&(f->data[2]|f->data[3]|f->data[4]|f->data[5]))lt_finish(now,LT_TARGET);
}
static void lt_service(uint32_t now){
 lt_bus(now);
 if(!lt.meta.active)return;
 if(!CanBridge_IsOpen()){lt_finish(now,LT_CLOSE);return;}
 if(!lt_idle(now)){lt_finish(now,LT_CONFLICT);return;}
 if(now-lt.last_poll>=300u){lt_finish(now,LT_LINK);return;}
 if(now-lt.meta.start>=30000u){lt_finish(now,LT_LIMIT);return;}
 if(lt.meta.trigger&&now-lt.meta.trigger_at>=500u){lt_finish(now,LT_POST);return;}
 if(lt.waiting){
  if(now-lt.last_request>=20u)lt_finish(now,LT_TIMEOUT);
  return;
 }
 if(now-lt.last_request>=145u){lt_finish(now,LT_LATE);return;}
 if(!lt.due_code||now-lt.due_at<4u)return;
 if(now-lt.due_at>=20u){lt_finish(now,LT_LATE);return;}
 /* Lowest priority. Only one short single-frame read with all TX slots free.
  * X protocol 31 encoder, 27 phase current, 37 position error, 34 target.
  * The original 35 and 36 sweep stays unchanged. */
 if(!lt_free(now)||
    (have_priority_tx&&now-last_priority_tx<10u))return;
 uint8_t code=lt.due_code;
 CanFrame_t f={.id=(uint32_t)step_id[0]<<8,.ext=1,.dlc=2,.data={code,0x6b}};
 if(can2_send(&f,step_id[0],false)){
  lt.due_code=0;lt.waiting=code;lt.sent=false;lt.last_request=now;lt.meta.requested++;
 }
}

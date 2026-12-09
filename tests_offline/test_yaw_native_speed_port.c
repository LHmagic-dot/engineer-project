/* Native mode3 through the shipping APP/CAN2 adapter, using in-memory HAL. */
#define STOP_INTEGRATION_ENTRY old_integration_main
#include "test_mechanism_stop_integration.c"
#undef STOP_INTEGRATION_ENTRY
int main(void){
 setup_start(DM_WAIT_ENABLED,14,false);state.armed=false;state.active_axis=255;
 yaw.state=DM_DONE;yaw.mode=3;yaw.mode_verified=yaw.prepared=true;yaw.mode_uncertain=false;yaw.armed=false;
 yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;
 diag_speed_valid=3;diag_speed_rpm10[0]=diag_speed_rpm10[1]=0;
 diag_speed_at[0]=diag_speed_at[1]=now;stationary_samples[0]=stationary_samples[1]=2;
 assert(MP_YawControlMode()==3&&MP_SetYawTrial(250,now));
 assert(MP_YawTrialPendingMs(now)==250&&MP_YawTrialIntentValid(250));
 yaw.trial_pending_ms=0;yaw.trial_run_ms=250;yaw.state=DM_RUNNING;yaw.manual=true;
 yaw.limits=(DM_Limits){12.5f,1,10};yaw.gear_ratio=10;
 yaw.native_accel=.004f;yaw.native_decel=-.004f;yaw.native_max_speed=1.2f;
 yaw.manual_velocity=-.025f;yaw.manual_ms=now;yaw.feedback.status=1;yaw.feedback.position=0;
 yaw.target_position=0;yaw.target_at=now-10;yaw.servo_at=now-10;yaw.command_velocity=0;
 yaw.last_poll=now;yaw.last_rx=now;yaw.last_tx=now-10;yaw.run_at=now;
 finish_all_tx();yaw_trace_begin();unsigned first=sends;DM_Poll(&yaw,now);
 assert(sends==first+1&&!last_frame.ext&&last_frame.id==0x201&&last_frame.dlc==4);
 float velocity;memcpy(&velocity,last_frame.data,4);assert(velocity<0&&velocity>=-.00401f);
 CanFrame_t feedback=disabled_feedback();feedback.data[0]=0x11;enqueue(feedback);
 finish_all_tx();MP_Service(now+1);now++;
 yaw.state=DM_DONE;yaw.feedback.status=0;yaw.feedback.velocity=0;yaw.last_rx=now;finish_all_tx();MP_Service(now+1);now++;
 MP_YawTraceEntry e;MP_YawTraceInfo info;
 assert(MP_GetYawTraceInfo(&info)&&info.frozen&&info.count==1);
 assert(MP_GetYawTraceEntry(0,&e)&&e.tx_valid&&e.tx_id==0x201);
 memcpy(&velocity,e.tx,4);assert(velocity<0&&velocity>=-.00401f);
 for(unsigned i=4;i<8;i++)assert(e.tx[i]==0);
 assert(MP_StoppedMask(now)&1u);
 /* Read back the actual drive after enable/disable, without rewriting it. */
 uint8_t reg=0;uint32_t raw=0,at=0;finish_all_tx();
 assert(!MP_QueryYawReadback(0x55,now));unsigned prior=sends;
 assert(MP_QueryYawReadback(0x19,now)&&sends==prior+1&&last_frame.id==0x7ff&&last_frame.dlc==4&&last_frame.data[2]==0x33);
 assert(MP_Busy()&&!MP_GetYawReadback(&reg,&raw,&at,now));
 assert(!MP_QueryYawReadback(0x1a,now));
 assert(!MP_VerifyYawStopped(now)&&yaw.state==DM_DONE&&sends==prior+1);
 assert(!MP_Reset()&&yaw.state==DM_DONE&&sends==prior+1);
 uint32_t expected=bits(.00744f);CanFrame_t answer={.id=0,.dlc=8,.data={1,0,0x33,0x19}};
 memcpy(answer.data+4,&expected,4);enqueue(answer);finish_all_tx();MP_Service(now+1);now++;
 assert(MP_GetYawReadback(&reg,&raw,&at,now)&&reg==0x19&&raw==expected&&at==now);
 assert(yaw.state==DM_DONE&&yaw.feedback.status==0);finish_all_tx();
 now+=151;yaw.last_rx=now;for(unsigned i=0;i<4;i++)wheel_at[i]=now;
 have_service=false;finish_all_tx();MP_Service(now);
 assert(!MP_Busy());yaw.state=DM_RUNNING;assert(!MP_QueryYawReadback(0x1a,now));yaw.state=DM_DONE;
 /* A reply after the deadline cannot validate the new query; cooldown and
  * validity expiry use unsigned tick differences across wrap. */
 now=UINT32_MAX-40u;have_service=false;finish_all_tx();yaw.last_rx=now;
 for(unsigned i=0;i<4;i++)wheel_at[i]=now;
 assert(MP_QueryYawReadback(0x1a,now));
 now+=101;answer.data[3]=0x1a;enqueue(answer);finish_all_tx();MP_Service(now);
 assert(!MP_GetYawReadback(&reg,&raw,&at,now)&&MP_Busy());
 now+=50;have_service=false;finish_all_tx();yaw.last_rx=now;
 for(unsigned i=0;i<4;i++){wheel_at[i]=now;}MP_Service(now);assert(!MP_Busy());
 assert(MP_QueryYawReadback(0x19,now));answer.data[3]=0x19;enqueue(answer);finish_all_tx();MP_Service(now+1);now++;
 assert(MP_GetYawReadback(&reg,&raw,&at,now));assert(!MP_GetYawReadback(&reg,&raw,&at,now+1000u));
 now+=151;have_service=false;finish_all_tx();yaw.last_rx=now;
 for(unsigned i=0;i<4;i++){wheel_at[i]=now;}MP_Service(now);finish_all_tx();
 assert(MP_Reset()&&!MP_GetYawReadback(&reg,&raw,&at,now));
 puts("PASS native3 real adapter: staged trial, selected mode, signed 4byte velocity, trace padding and stopped proof");
 return 0;
}

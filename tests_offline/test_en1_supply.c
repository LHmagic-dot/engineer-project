/* Exercise the EN1 diagnostic path against the actual APP and CAN2 adapter. */
#define STOP_INTEGRATION_ENTRY supply_integration
#include "test_mechanism_stop_integration.c"
#undef STOP_INTEGRATION_ENTRY

static void cold(void) {
 setup_start(DM_IDLE,0,false);
 state.armed=false;state.active_axis=255;
 yaw.have_feedback=yaw.armed=yaw.manual=false;
 yaw_probe_seen=true;yaw_probe_at=now;
 finish_all_tx();last_query=yaw_probe_tx=now;
}
static void close_during_probe(void){
 for(unsigned replied=0;replied<2;replied++){
  cold();uint32_t opened=now;
  assert(Mechanism_Command("UNR3C",5)&&strstr(app_reply,"UNR,ok=1,valid=0"));
  finish_all_tx();
  if(replied){
   CanFrame_t f={.id=0,.dlc=8,.data={1,0,0x33,0x3c,0,0,0xc0,0x41}};
   enqueue(f);now++;Mechanism_Service();assert(yaw_read_valid);
  }
  /* Exactly the stop/close order used by SLCAN C. Preserve isolation. */
  Mechanism_Stop();bridge_is_open=false;finish_all_tx();now++;Mechanism_Service();
  assert(!state.fault&&!parallel.fault&&!MP_Fault()&&!wheel_stop_pending);
  assert(!yaw_read_valid&&!yaw_read_waiting&&!state.armed&&!parallel.armed);
  bridge_is_open=true;assert(MP_Busy()&&!MP_QueryYawReadback(0x3c,now));
  now=opened+150u;have_service=false;finish_all_tx();Mechanism_Service();
  assert(!MP_Busy()&&!state.fault&&!MP_Fault());
 }
 /* Unexpected movement, a real CAN2 failure or closing while a drive is
  * preparing must still latch, even if the most recent read was voltage. */
 cold();assert(MP_QueryYawReadback(0x3c,now));finish_all_tx();wheel_rpm[1]=2;
 now++;Mechanism_Service();assert(state.fault&&!strcmp(app_fault_reason,"CHASSIS_FEEDBACK"));
 cold();assert(MP_QueryYawReadback(0x3c,now));finish_all_tx();Mechanism_Stop();
 bridge_is_open=false;can2_fault=true;now++;Mechanism_Service();
 assert(state.fault&&MP_Fault());bridge_is_open=true;
 cold();step_enabling=1;bridge_is_open=false;now++;Mechanism_Service();
 assert(state.fault);bridge_is_open=true;
}
int main(void){
 close_during_probe();
 cold();
 assert(Mechanism_Command("U?",2));
 assert(strstr(app_reply,",vp=1"));
 assert(!MP_QueryYawReadback(0x19,now));
 yaw_probe_seen=false;assert(!MP_QueryYawReadback(0x3c,now));yaw_probe_seen=true;
 yaw_probe_at=now-500;assert(!MP_QueryYawReadback(0x3c,now));yaw_probe_at=now;
 wheel_rpm[2]=1;assert(!MP_QueryYawReadback(0x3c,now));wheel_rpm[2]=0;
 yaw.state=DM_FAULT;assert(!MP_QueryYawReadback(0x3c,now));yaw.state=DM_IDLE;
 yaw.armed=true;assert(!MP_QueryYawReadback(0x3c,now));yaw.armed=false;
 unsigned prior=sends;
 assert(Mechanism_Command("UNR3C",5)&&strstr(app_reply,"UNR,ok=1,valid=0"));
 char expected[48];snprintf(expected,sizeof expected,",reg=60,raw=00000000,at=%lu",(unsigned long)now);
 assert(strstr(app_reply,expected));
 assert(sends==prior+1&&last_frame.id==0x7ff&&!last_frame.ext&&last_frame.dlc==4);
 assert(!memcmp(last_frame.data,(uint8_t[]){1,0,0x33,0x3c},4));
 assert(MP_Busy()&&!MP_VerifyYawStopped(now)&&!MP_QueryYawReadback(0x3c,now));
 CanFrame_t f={.id=0,.dlc=8,.data={1,0,0x33,0x3c}};
 uint32_t v=1100880512u;memcpy(f.data+4,&v,4);enqueue(f);finish_all_tx();now++;
 assert(Mechanism_Command("UNR?",4)&&strstr(app_reply,"UNR,ok=1,valid=1,reg=60,raw=419E1A80"));
 assert(!state.fault&&!MP_Fault()&&!state.armed&&!parallel.armed&&yaw.state==DM_IDLE);
 assert(!yaw.have_feedback&&!yaw.prepared&&sends==prior+1);
 now+=151;have_service=false;for(unsigned i=0;i<4;++i)wheel_at[i]=now;
 MP_Service(now);assert(!MP_Busy());finish_all_tx();
 assert(MP_QueryYawReadback(0x3c,now));
 now+=101;have_service=false;enqueue(f);finish_all_tx();MP_Service(now);
 uint8_t reg;uint32_t raw,at;
 assert(!MP_GetYawReadback(&reg,&raw,&at,now));
 assert(!yaw.have_feedback&&!yaw.prepared&&!state.armed&&!parallel.armed);
 puts("PASS cold EN1 read-only VBUS, fresh standstill, low supply, timeout, no arming");
 return 0;
}

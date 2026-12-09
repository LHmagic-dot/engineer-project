#define main old_port_fixture
#include "test_mechanism_port.c"
#undef main
static void seed(float velocity,unsigned active_limit){
 if(can2_ready)finish_all_tx();
 MP_Init();now+=20;inputs=active_limit;
 yaw.state=DM_HOLDING;yaw.manual=yaw.point_active=yaw.point_hold=yaw.point_arrived=true;
 yaw.mode=3;yaw.mode_verified=true;yaw.mode_uncertain=false;yaw.have_feedback=true;
 yaw.feedback.status=1;yaw.feedback.velocity=0;yaw.feedback.position=0;yaw.final_target=yaw.target_position=0;
 yaw.limits=(DM_Limits){12.5f,1,10};yaw.servo_velocity=velocity;yaw.command_velocity=0;
 yaw.last_rx=yaw.last_poll=yaw.last_tx=yaw.manual_ms=yaw.servo_at=now;
}
int main(void){
 seed(-.01f,RC_YAW_NEG_PIN);MP_Service(now);assert(yaw.state==DM_FAULT&&!yaw.point_arrived);
 seed(.01f,RC_YAW_POS_PIN);MP_Service(now);assert(yaw.state==DM_FAULT&&!yaw.point_arrived);
 seed(.01f,RC_YAW_NEG_PIN);MP_Service(now);assert(yaw.state==DM_HOLDING);
 puts("PASS configured yaw limits supervise held correction direction");return 0;
}

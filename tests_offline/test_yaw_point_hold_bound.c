#define POINT_HOLD_ENTRY point_hold_unbounded_unused
#include "test_yaw_point_hold.c"
#undef POINT_HOLD_ENTRY
int main(void){
 DM_Controller m;Motor b;
 for(unsigned wrap=0;wrap<2;wrap++){
  (void)holding(&m,&b,.2f);CHECK(m.trial_window_active);
  if(wrap)m.enabled_at=UINT32_MAX-1000u;
  uint32_t t=m.enabled_at+1799;m.last_poll=m.last_rx=m.manual_ms=t;m.servo_at=t-1;m.last_tx=t;b.clock=t;DM_Poll(&m,t);
  CHECK(m.state==DM_HOLDING&&m.point_arrived);
  t++;m.last_poll=m.last_rx=m.manual_ms=t;b.clock=t;DM_Poll(&m,t);
  CHECK(m.state==DM_FAULT&&m.fault==DM_STOP_TIMEOUT&&!m.point_arrived);
 }
 printf("HOLD BOUND %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

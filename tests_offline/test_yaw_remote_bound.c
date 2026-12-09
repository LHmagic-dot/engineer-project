#define REMOTE_TEST_ENTRY remote_continuous_unused
#include "test_yaw_remote.c"
#undef REMOTE_TEST_ENTRY
int main(void){
 DM_Controller m;Motor b;uint32_t t=remote_running(&m,&b,.5f);
 CHECK(m.state==DM_RUNNING&&m.trial_window_active&&m.trial_run_ms==0);
 b.clock=t;DM_Frame moved=feedback(&m,m.trial_origin+.316f,0,0,1);DM_OnFrame(&m,&moved,t);
 CHECK(m.state==DM_FAULT&&m.fault==DM_TOO_FAR);
 t=remote_running(&m,&b,.5f);t=m.enabled_at+1800;
 m.last_poll=m.last_rx=m.manual_ms=t;m.servo_at=t-10;b.clock=t;DM_Poll(&m,t);
 CHECK(m.state==DM_FAULT&&m.fault==DM_STOP_TIMEOUT);
 printf("REMOTE BOUNDS %u checks, %u failures\n",checks,failures);return failures?EXIT_FAILURE:EXIT_SUCCESS;
}

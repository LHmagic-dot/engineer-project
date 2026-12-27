/* Test reference only. In this translation unit the EN1 switch selects the
 * new restart trajectory and its extra guard. Keep the original 80 ms rise.
 * All other bridge, CAN, watchdog and stepper objects remain EN1. */
#ifndef TEST_YAW_REFERENCE
#error "Only the offline reference bench may include this source"
#endif
#undef RC_ENCODER_MANUAL
#define RC_ENCODER_MANUAL 0
#include "../Core/Src/dm_j4310_yaw_guard.c"

/* Name the CAN2 HAL stubs independently. The other translation unit uses
 * the CAN1 HAL stubs and real CAN bridge (both are host-only). */
#define TEST_CAN1_REPLAY
#define TEST_DEPLOYED_CONFIG
#define HAL_GetTick ReplayCAN2_Tick
#define HAL_CAN_Start ReplayCAN2_Start
#define HAL_CAN_Stop ReplayCAN2_Stop
#define HAL_CAN_ConfigFilter ReplayCAN2_Filter
#define HAL_CAN_AbortTxRequest ReplayCAN2_Abort
#define HAL_CAN_GetTxMailboxesFreeLevel ReplayCAN2_Free
#define HAL_CAN_AddTxMessage ReplayCAN2_Send
#define HAL_CAN_GetRxFifoFillLevel ReplayCAN2_Count
#define HAL_CAN_GetRxMessage ReplayCAN2_Rx
#define main unused_can2_fixture
#include "test_mechanism_port.c"
#undef main

void Replay_ResetWheels(void){wheel_seen=0;}

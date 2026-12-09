#ifndef YAW_BREAKAWAY_PROBE_H
#define YAW_BREAKAWAY_PROBE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    YB_IDLE,
    YB_ACTIVE,
    YB_DONE_MOVEMENT,
    YB_DONE_TIMEOUT,
    YB_STOPPED,
    YB_FAULT
} YB_Status;

typedef enum {
    YB_REASON_NONE,
    YB_REASON_POSITION_MOVEMENT,
    YB_REASON_VELOCITY_MOVEMENT,
    YB_REASON_TIMEOUT,
    YB_REASON_STOP,
    YB_REASON_NONFINITE,
    YB_REASON_TIME,
    YB_REASON_OVERSPEED,
    YB_REASON_TRAVEL
} YB_Reason;

typedef struct {
    YB_Status status;
    YB_Reason reason;
    uint32_t start_ms;
    uint32_t last_ms;
    float start_position;
    float cap_nm;
    int8_t sign;
} YB_State;

/* Non-null state required. Reset is explicit authorization for a new Start.
 * Position is radians, raw_velocity rad/s, torque cap/output Nm. */
void YB_Reset(YB_State *state);
/* Only IDLE may start. sign must be +/-1, position finite and cap finite in
 * [0.01,0.30]. Rejected starts never change state or either clock. */
bool YB_Start(YB_State *state, uint32_t now, float position, int sign, float cap_nm);
/* Same-tick updates are allowed. Gap/backwards time >30ms faults; natural
 * uint32 wrap is valid. Only ACTIVE can return nonzero torque. Terminal states
 * require Reset before another Start. Hard guards precede movement/timeout. */
float YB_Update(YB_State *state, uint32_t now, float position, float raw_velocity);
/* Explicit cancellation is terminal, including when called before Start. */
void YB_Stop(YB_State *state);

#endif

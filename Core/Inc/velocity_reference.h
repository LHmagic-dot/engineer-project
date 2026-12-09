#ifndef VELOCITY_REFERENCE_H
#define VELOCITY_REFERENCE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {float x1,x2,x3;} VR_State;
typedef struct {float velocity,acceleration,jerk,displacement;} VR_Output;
/* Exact three-pole response to a held velocity target. Radians and seconds.
 * This pure trajectory function does not implement a device watchdog. */
bool VR_Advance(VR_State *state,float target,uint32_t elapsed_ms,float tau,VR_Output *out);
#endif

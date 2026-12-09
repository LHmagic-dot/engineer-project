#ifndef YAW_POINT_PLAN_H
#define YAW_POINT_PLAN_H
#include <stdbool.h>
#include <stdint.h>
/* Relative position in radians; derivatives use seconds. No feedback input. */
typedef struct {float delta;uint32_t duration_ms;} YP_Plan;
typedef struct {float position,velocity,acceleration,jerk;} YP_Sample;
bool YP_Create(YP_Plan *plan,float delta,float max_velocity,float max_acceleration,float max_jerk);
bool YP_Evaluate(const YP_Plan *plan,uint32_t elapsed_ms,YP_Sample *sample);
#endif

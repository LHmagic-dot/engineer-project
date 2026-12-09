#ifndef YAW_HOST_SPEED_H
#define YAW_HOST_SPEED_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { YV_IDLE, YV_ACTIVE, YV_STOPPED, YV_FAULT } YV_Status;
typedef enum {
    YV_REASON_NONE, YV_REASON_STOP, YV_REASON_NONFINITE,
    YV_REASON_FEEDBACK_TIME, YV_REASON_CONTROL_TIME, YV_REASON_RAW_SPEED,
    YV_REASON_REFERENCE, YV_REASON_REVERSAL, YV_REASON_COMMIT
} YV_Reason;
enum { YV_LIMIT_AMPLITUDE = 1, YV_LIMIT_SLEW = 2, YV_LIMIT_INTEGRAL = 4 };

typedef struct {
    YV_Status status;
    YV_Reason reason;
    bool ready;
    float est_velocity;
    float integral_nm;
    float committed_nm;
    float output_nm;
    uint8_t limited_flags;
    uint8_t window_count;
    uint32_t window_age_ms;
    uint32_t window_span_ms;
    uint32_t start_ms;
    uint32_t last_update_ms;
    float start_position;
    float cap_nm;
    int8_t direction;
    /* Internal history; diagnostics above are read-only to callers. */
    uint32_t at[5];
    float position[5];
} YV_State;

void YV_Reset(YV_State *state);
/* IDLE only, finite position and cap in [.05,.30]. Rejection changes nothing.
 * Start does not fabricate a feedback sample; PushFeedback fills the window. */
bool YV_Start(YV_State *state, uint32_t now, float position, float cap_nm);
/* Distinct receive timestamps only. Same tick replaces the latest position.
 * Raw speed guard runs even for duplicates, before estimator handling.
 * Backwards/gap>30ms timestamps fault; natural uint32 wrap is supported. */
bool YV_PushFeedback(YV_State *state, uint32_t at, float position, float raw_velocity);
/* Torque Nm, fixed P=.5/I=.5, FF=.10 quintic fade, Icap=.30. Update gaps>30ms
 * or backwards time fault; same tick is allowed without integral/slew advance.
 * Incomplete/old windows output0/resetI; future timestamps fault. Nonzero sign reversal faults;
 * |reference|<.003 forces0/resetI. Stop/fault terminals need explicit Reset. */
float YV_Update(YV_State *state, uint32_t now, float reference_rad_s);
/* Actual MIT wire-quantized torque becomes the next slew baseline. A normal
 * one-LSB (20/4095Nm) quantization difference is permitted. Invalid commits
 * fault. Only successful actual transmissions should be committed. */
bool YV_Commit(YV_State *state, float applied_nm);
void YV_Stop(YV_State *state);

#endif

#ifndef X_STEP_TRACKER_H
#define X_STEP_TRACKER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool active;
    int64_t origin_counts;
    double reference_deg;
    float error_deg;
    int16_t previous_rpm10;
    uint32_t last_ms;
} XT_State;

/* X firmware 0x36 signed magnitude: one position count is 0.1 degree.
 * Timestamps are local receive times in the same uint32 millisecond clock. */
typedef struct {
    bool position_valid;
    bool speed_valid;
    bool position_negative;
    uint32_t position_mag;
    uint32_t position_at;
    uint32_t speed_at;
    int16_t speed_rpm10;
} XT_Sample;

typedef enum {
    XT_OK,
    XT_WAIT_FEEDBACK,
    XT_STALE,
    XT_TRACKING_ERROR,
    XT_BAD_TIME
} XT_Result;

void XT_Reset(XT_State *state);
/* Non-null pointers, direction +/-1, and limit_rpm10 >= 1 are required.
 * requested_rpm10 and output are logical signed 0.1 RPM. The reference uses
 * the previous request, never the corrected output. Feedback speed is physical.
 * Request zero resets the complete state without requiring feedback.
 * Failures output zero and deactivate; diagnostic/reference fields survive.
 * The caller owns fault latching, stopping, and explicit reset after a fault. */
XT_Result XT_Update(XT_State *state, const XT_Sample *sample, int direction,
                    int16_t requested_rpm10, int16_t limit_rpm10,
                    uint32_t now, int16_t *output);

#endif

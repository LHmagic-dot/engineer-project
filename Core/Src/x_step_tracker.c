#include "x_step_tracker.h"
#include "competition_arm.h"

#include <math.h>

void XT_Reset(XT_State *state) {
    *state = (XT_State){0};
}

XT_Result XT_Update(XT_State *state, const XT_Sample *sample, int direction,
                    int16_t requested_rpm10, int16_t limit_rpm10,
                    uint32_t now, int16_t *output) {
    *output = 0;
    if (requested_rpm10 == 0) {
        XT_Reset(state);
        return XT_OK;
    }

    const uint32_t position_age = (uint32_t)(now - sample->position_at);
    const uint32_t speed_age = (uint32_t)(now - sample->speed_at);
    /* Unsigned subtraction also rejects future timestamps: their age is large.
     * The valid receive window is strictly less than 300 ms across wrap. */
    if (!sample->position_valid || !sample->speed_valid ||
        position_age >= 300u || speed_age >= 300u) {
        const XT_Result result = state->active ? XT_STALE : XT_WAIT_FEEDBACK;
        state->active = false;
        return result;
    }

    const int64_t position = sample->position_negative
        ? -(int64_t)sample->position_mag : (int64_t)sample->position_mag;
    if (state->active) {
        const uint32_t elapsed = (uint32_t)(now - state->last_ms);
        if (elapsed >= 300u) {
            state->active = false;
            return XT_BAD_TIME;
        }
        state->reference_deg += (double)state->previous_rpm10 * .0006 * elapsed;
    } else {
        state->active = true;
        state->origin_counts = position;
        state->reference_deg = 0.0;
    }
    state->last_ms = now;
    state->previous_rpm10 = requested_rpm10;

    double measured = (double)(position - state->origin_counts) * .1 * direction;
    /* A speed sample preceding the position must not predict newer motion.
     * Both ages have already been bounded, including future-time rejection. */
    if ((uint32_t)(sample->speed_at - sample->position_at) < 0x80000000u) {
        measured += (double)sample->speed_rpm10 * direction * .0006 * position_age;
    }
    const double error = state->reference_deg - measured;
    state->error_deg = (float)error;
    const double tolerance = RC_COMPETITION_ARM
        ? fmin(18.0, 6.0 + .015 * fabs((double)requested_rpm10)) : 6.0;
    if (fabs(error) > tolerance) {
        state->active = false;
        return XT_TRACKING_ERROR;
    }

    /* Remove the deadband continuously before gain and integer quantization. */
    const double outside_deadband = error > .15 ? error - .15
        : (error < -.15 ? error + .15 : 0.0);
    const double correction = fmax(-7.0, fmin(7.0, outside_deadband * 2.0));
    int adjusted = (int)requested_rpm10 + (int)lround(correction);
    if (requested_rpm10 > 0 && adjusted < 1) adjusted = 1;
    if (requested_rpm10 < 0 && adjusted > -1) adjusted = -1;
    if (adjusted > limit_rpm10) adjusted = limit_rpm10;
    if (adjusted < -limit_rpm10) adjusted = -limit_rpm10;
    *output = (int16_t)adjusted;

    if (fabs(state->reference_deg) > 360.0) {
        /* Shift by the raw displacement, not predicted displacement. This
         * retains the same error when prediction is repeated next update. */
        state->reference_deg -= (double)(position - state->origin_counts) * .1 * direction;
        state->origin_counts = position;
    }
    return XT_OK;
}

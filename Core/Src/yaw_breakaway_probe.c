#include "yaw_breakaway_probe.h"

#include <math.h>

void YB_Reset(YB_State *state) {
    *state = (YB_State){0};
}

bool YB_Start(YB_State *state, uint32_t now, float position, int sign, float cap_nm) {
    if (state->status != YB_IDLE || !isfinite(position) || !isfinite(cap_nm) ||
        cap_nm < .01f || cap_nm > .30f || (sign != -1 && sign != 1)) return false;
    *state = (YB_State){YB_ACTIVE, YB_REASON_NONE, now, now, position, cap_nm, (int8_t)sign};
    return true;
}

static float fault(YB_State *state, YB_Reason reason) {
    state->status = YB_FAULT;
    state->reason = reason;
    return 0;
}

float YB_Update(YB_State *state, uint32_t now, float position, float raw_velocity) {
    if (state->status != YB_ACTIVE) return 0;
    if (!isfinite(position) || !isfinite(raw_velocity)) return fault(state, YB_REASON_NONFINITE);
    /* A backwards clock is a large unsigned gap; same-tick calls are valid. */
    if ((uint32_t)(now - state->last_ms) > 30u) return fault(state, YB_REASON_TIME);
    state->last_ms = now;
    if (fabsf(raw_velocity) > .15f) return fault(state, YB_REASON_OVERSPEED);
    /* Convert before subtraction, so opposite finite float extremes cannot
     * overflow the displacement calculation. Thresholds match float inputs. */
    const double travel = fabs((double)position - (double)state->start_position);
    if (travel >= (double).01f) return fault(state, YB_REASON_TRAVEL);
    if (travel >= (double).0015f || fabsf(raw_velocity) >= .02f) {
        state->status = YB_DONE_MOVEMENT;
        state->reason = travel >= (double).0015f
            ? YB_REASON_POSITION_MOVEMENT : YB_REASON_VELOCITY_MOVEMENT;
        return 0;
    }
    const uint32_t elapsed = (uint32_t)(now - state->start_ms);
    if (elapsed >= 800u) {
        state->status = YB_DONE_TIMEOUT;
        state->reason = YB_REASON_TIMEOUT;
        return 0;
    }
    const double u = (double)elapsed / 800.0;
    const double fraction = u*u*u * (10.0 + u*(-15.0 + 6.0*u));
    const float magnitude = (float)((double)state->cap_nm * fraction);
    return state->sign * magnitude;
}

void YB_Stop(YB_State *state) {
    /* Keep an earlier terminal cause available for diagnosis. */
    if (state->status != YB_IDLE && state->status != YB_ACTIVE) return;
    state->status = YB_STOPPED;
    state->reason = YB_REASON_STOP;
}

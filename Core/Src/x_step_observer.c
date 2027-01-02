#include "x_step_observer.h"
#include "competition_arm.h"

void XO_Reset(XO_State *state) {
    *state = (XO_State){0};
}

void XO_Update(XO_State *state, uint32_t magnitude, bool negative, uint32_t at) {
    if (state->count != 0u) {
        const unsigned previous = (state->next + 11u) % 12u;
        const uint32_t elapsed = (uint32_t)(at - state->at[previous]);
        if (elapsed == 0u) return;
        /* Backwards timestamps produce a large unsigned elapsed. */
        if (elapsed >= 500u) XO_Reset(state);
    }

    const int64_t position = negative ? -(int64_t)magnitude : (int64_t)magnitude;
    state->at[state->next] = at;
    state->position[state->next] = position;
    state->next = (uint8_t)((state->next + 1u) % 12u);
    if (state->count < 12u) ++state->count;
    state->valid = false;
    state->rpm10 = 0;

    uint32_t closest_age = 451u;
    unsigned closest = 0u;
    for (unsigned i = 0; i < state->count; ++i) {
        const uint32_t age = (uint32_t)(at - state->at[i]);
        /* A 250 ms window can retain 17.5 RPM of obsolete speed on a
         * 140 RPM/s braking ramp. Use the latest separated encoder pair. */
        if (age >= (RC_COMPETITION_ARM ? 50u : 250u) && age < closest_age) {
            closest_age = age;
            closest = i;
        }
    }
    if (closest_age > 450u) return;

    /* Signed-magnitude uint32 input bounds the difference to +/-8589934590.
     * Multiplication by 1000 and rounding both fit safely within int64. */
    int64_t numerator = (position - state->position[closest]) * 1000;
    const int64_t denominator = (int64_t)6 * closest_age;
    numerator += numerator < 0 ? -(denominator / 2) : denominator / 2;
    int64_t rpm10 = numerator / denominator;
    if (rpm10 > 30000) rpm10 = 30000;
    if (rpm10 < -30000) rpm10 = -30000;
    state->rpm10 = (int16_t)rpm10;
    state->valid = true;
}

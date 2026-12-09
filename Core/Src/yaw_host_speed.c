#include "yaw_host_speed.h"

#include <float.h>
#include <math.h>

static double bound(double value, double lo, double hi) {
    return value < lo ? lo : (value > hi ? hi : value);
}

static void fault(YV_State *s, YV_Reason reason) {
    s->status = YV_FAULT;
    s->reason = reason;
    s->ready = false;
    s->integral_nm = s->output_nm = 0;
    s->limited_flags = 0;
}

void YV_Reset(YV_State *s) {
    *s = (YV_State){0};
    s->window_age_ms = UINT32_MAX;
}

bool YV_Start(YV_State *s, uint32_t now, float position, float cap_nm) {
    if (s->status != YV_IDLE || !isfinite(position) || !isfinite(cap_nm) ||
        cap_nm < .05f || cap_nm > .30f) return false;
    YV_Reset(s);
    s->status = YV_ACTIVE;
    s->start_ms = s->last_update_ms = now;
    s->start_position = position;
    s->cap_nm = cap_nm;
    return true;
}

static bool estimate(YV_State *s) {
    if (s->window_count != 5) return true;
    /* Relative times and positions avoid cancellation of large absolute
     * encoder offsets. Convert before subtracting finite float extremes. */
    double t[5], p[5], mean_t = 0, mean_p = 0;
    for (unsigned i = 0; i < 5; ++i) {
        t[i] = (double)(uint32_t)(s->at[i] - s->at[0]) * .001;
        p[i] = (double)s->position[i] - (double)s->position[0];
        mean_t += t[i] * .2;
        mean_p += p[i] * .2;
    }
    double numerator = 0, denominator = 0;
    for (unsigned i = 0; i < 5; ++i) {
        numerator += (t[i] - mean_t) * (p[i] - mean_p);
        denominator += (t[i] - mean_t) * (t[i] - mean_t);
    }
    const double velocity = numerator / denominator;
    if (!isfinite(velocity) || fabs(velocity) > FLT_MAX) {
        fault(s, YV_REASON_NONFINITE);
        return false;
    }
    s->est_velocity = (float)velocity;
    return true;
}

bool YV_PushFeedback(YV_State *s, uint32_t at, float position, float raw_velocity) {
    if (s->status != YV_ACTIVE) return false;
    if (!isfinite(position) || !isfinite(raw_velocity)) {
        fault(s, YV_REASON_NONFINITE);
        return false;
    }
    if (fabsf(raw_velocity) > .15f) {
        fault(s, YV_REASON_RAW_SPEED);
        return false;
    }
    const uint32_t previous = s->window_count ? s->at[s->window_count - 1u] : s->start_ms;
    if ((uint32_t)(at - previous) > 30u) {
        fault(s, YV_REASON_FEEDBACK_TIME);
        return false;
    }
    if (s->window_count && at == previous) {
        s->position[s->window_count - 1u] = position;
    } else {
        if (s->window_count == 5) {
            for (unsigned i = 0; i < 4; ++i) {
                s->at[i] = s->at[i+1u];
                s->position[i] = s->position[i+1u];
            }
        } else {
            ++s->window_count;
        }
        s->at[s->window_count - 1u] = at;
        s->position[s->window_count - 1u] = position;
    }
    s->window_span_ms = (uint32_t)(at - s->at[0]);
    return estimate(s);
}

static double limited(YV_State *s, double raw, double dt, uint8_t *flags) {
    const double desired = bound(raw, -(double)s->cap_nm, s->cap_nm);
    if (raw != desired) *flags |= YV_LIMIT_AMPLITUDE;
    const double previous = s->committed_nm;
    double output;
    if (previous * desired < 0) {
        const double unload_time = fabs(previous) / 2.0;
        if (unload_time >= dt) output = previous - copysign(2.0 * dt, previous);
        else output = copysign(fmin(fabs(desired), .4 * (dt - unload_time)), desired);
    } else {
        const double rate = fabs(desired) > fabs(previous) ? .4 : 2.0;
        output = previous + bound(desired - previous, -rate * dt, rate * dt);
    }
    if (fabs(output - desired) > 1e-9) *flags |= YV_LIMIT_SLEW;
    /* Wire quantization may put committed torque just outside the cap. The
     * next unquantized request always remains inside its configured cap. */
    return bound(output, -(double)s->cap_nm, s->cap_nm);
}

float YV_Update(YV_State *s, uint32_t now, float reference_rad_s) {
    if (s->status != YV_ACTIVE) return 0;
    if (!isfinite(reference_rad_s)) {
        fault(s, YV_REASON_NONFINITE);
        return 0;
    }
    if (fabsf(reference_rad_s) > .1f) {
        fault(s, YV_REASON_REFERENCE);
        return 0;
    }
    const uint32_t elapsed = (uint32_t)(now - s->last_update_ms);
    if (elapsed > 30u) {
        fault(s, YV_REASON_CONTROL_TIME);
        return 0;
    }
    s->last_update_ms = now;
    s->limited_flags = 0;
    if (s->window_count) {
        s->window_age_ms = (uint32_t)(now - s->at[s->window_count - 1u]);
        if (s->window_age_ms >= 0x80000000u) {
            fault(s, YV_REASON_FEEDBACK_TIME);
            return 0;
        }
    }
    s->ready = s->window_count == 5 && s->window_span_ms >= 30u &&
        s->window_age_ms <= 30u && (uint32_t)(now - s->at[0]) <= 60u;
    const int8_t direction = reference_rad_s < 0 ? -1 : (reference_rad_s > 0 ? 1 : 0);
    if (direction && s->direction && s->direction != direction) {
        fault(s, YV_REASON_REVERSAL);
        return 0;
    }
    if (direction) s->direction = direction;
    if (fabsf(reference_rad_s) < .003f) {
        s->integral_nm = s->output_nm = 0;
        return 0;
    }
    if (!s->ready) {
        s->integral_nm = s->output_nm = 0;
        return 0;
    }
    const double error = (double)reference_rad_s - s->est_velocity;
    const double dt = (double)elapsed * .001;
    const double proposed = s->integral_nm + .5 * error * dt;
    double integral = bound(proposed, -.30, .30);
    if (integral != proposed) s->limited_flags |= YV_LIMIT_INTEGRAL;
    const double u = bound(fabs((double)reference_rad_s) / .01, 0, 1);
    const double feedforward = direction * .10 * u*u*u * (10 + u*(-15 + 6*u));
    double raw = .5 * error + integral + feedforward;
    double output = limited(s, raw, dt, &s->limited_flags);
    /* Conditional integration covers BOTH cap and slew. Opposite-sign error
     * may unwind the integral even while the actuator remains constrained. */
    if (error * (raw - output) > 1e-12) {
        integral = s->integral_nm;
        raw = .5 * error + integral + feedforward;
        output = limited(s, raw, dt, &s->limited_flags);
    }
    s->integral_nm = (float)integral;
    s->output_nm = (float)output;
    return s->output_nm;
}

bool YV_Commit(YV_State *s, float applied_nm) {
    if (!isfinite(applied_nm)) {
        if (s->status == YV_ACTIVE) fault(s, YV_REASON_NONFINITE);
        return false;
    }
    const float tolerance = 20.0f/4095.0f + .000002f;
    const float requested = s->status == YV_ACTIVE ? s->output_nm : 0;
    if (fabsf(applied_nm - requested) > tolerance ||
        (s->status == YV_ACTIVE && fabsf(applied_nm) > s->cap_nm + tolerance)) {
        if (s->status == YV_ACTIVE) fault(s, YV_REASON_COMMIT);
        return false;
    }
    s->committed_nm = applied_nm;
    return true;
}

void YV_Stop(YV_State *s) {
    if (s->status != YV_IDLE && s->status != YV_ACTIVE) return;
    s->status = YV_STOPPED;
    s->reason = YV_REASON_STOP;
    s->ready = false;
    s->integral_nm = s->output_nm = 0;
    s->limited_flags = 0;
}

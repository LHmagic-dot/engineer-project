/* Deterministic software integration model, not a physical motor model.
 * Real PV/XT/XO are exercised; CAN delivery, readiness, stop proof and the
 * adapter fault latch below are test fixtures, not production adapter code.
 * CI parameters: 10ms integration, 40ms command renewal, 70ms feedback,
 * 0.1 degree position quantization, tau=0/40/100ms, gain=0.8/1.0/1.2.
 * Axis2 PV effort +/-160 maps through effort*100/1000 to +/-16 rpm10.
 * Axis0/1 use generic numerical units; their real actuator mappings are not
 * modeled. Only axis2 has a modeled physical position and speed.
 */
#include "mechanism_parallel.h"
#include "x_step_observer.h"
#include "x_step_tracker.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(expr) do { ++checks; if (!(expr)) { ++failures; \
    printf("FAIL %s:%d: %s\n", __func__, __LINE__, #expr); } } while (0)

enum FaultKind {FAULT_NONE, FAULT_TRACKER, FAULT_NATIVE_SPEED, FAULT_POSITION_SPEED};
typedef struct {
    PV_State pv;
    XT_State tracker;
    XO_State observer;
    XT_Sample feedback;
    uint32_t start, elapsed, now, fault_at, zero_at[3];
    uint16_t sequence;
    int16_t target[3], applied[3];
    double velocity[3], position_deg, gain, tau_ms;
    int direction;
    bool renew, feedback_enabled, stuck, adapter_fault;
    bool stop_wait[3], proof[3], hold_proof[3];
    unsigned zero_samples[3], nonzero_calls[3], zero_calls[3];
    unsigned premature_restart, position_frames, observer_updates;
    unsigned native_moving_override;
    enum FaultKind fault_kind;
    XT_Result tracker_fault;
    float error_at_fault;
} Sim;

static void apply_zero(Sim *s, unsigned axis) {
    if (!s->stop_wait[axis]) {
        s->stop_wait[axis] = true;
        s->zero_at[axis] = s->now;
        s->zero_samples[axis] = 0;
        s->proof[axis] = false;
    }
    s->applied[axis] = 0;
    if (axis == 2) {
        int16_t zero = 99;
        CHECK(XT_Update(&s->tracker, &s->feedback, s->direction, 0, 100, s->now, &zero) == XT_OK);
        CHECK(zero == 0); CHECK(!s->tracker.active);
    }
}

static void adapter_fault(Sim *s, enum FaultKind kind, XT_Result result) {
    if (s->adapter_fault) return;
    s->adapter_fault = true;
    s->fault_kind = kind;
    s->tracker_fault = result;
    s->fault_at = s->now;
    s->error_at_fault = s->tracker.error_deg;
    /* A protection must remove actual drive even before PV notices lost ready. */
    apply_zero(s, 2);
}

static bool output(void *context, unsigned axis, int16_t request) {
    Sim *s = context;
    CHECK(axis < 3);
    if (axis >= 3) return false;
    if (request == 0) {
        ++s->zero_calls[axis];
        apply_zero(s, axis);
        return true;
    }
    if (s->adapter_fault) return false;
    if (s->stop_wait[axis] && !s->proof[axis]) {
        ++s->premature_restart;
        return false;
    }
    int16_t actual = request;
    if (axis == 2) {
        int16_t requested_rpm10 = (int16_t)((int)request * 100 / 1000);
        if (!requested_rpm10) requested_rpm10 = request < 0 ? -1 : 1;
        /* Match the adapter: position-window speed predicts after position;
         * the independent native speed remains available for hard protection. */
        XT_Sample sample = s->feedback;
        sample.speed_at = sample.position_at;
        sample.speed_rpm10 = s->observer.valid ? s->observer.rpm10 : 0;
        const XT_Result result = XT_Update(&s->tracker, &sample, s->direction,
                                           requested_rpm10, 100, s->now, &actual);
        if (result != XT_OK) {
            CHECK(actual == 0);
            if (result != XT_WAIT_FEEDBACK) adapter_fault(s, FAULT_TRACKER, result);
            return false;
        }
        CHECK(actual != 0); CHECK((actual > 0) == (request > 0));
        CHECK(abs(actual) <= 100);
    }
    s->stop_wait[axis] = false;
    s->proof[axis] = false;
    s->applied[axis] = actual;
    ++s->nonzero_calls[axis];
    return true;
}

static uint8_t stopped(const Sim *s) {
    uint8_t mask = 0;
    for (unsigned axis = 0; axis < 3; ++axis)
        if (s->proof[axis]) mask |= (uint8_t)(1u << axis);
    return mask;
}

static void publish_feedback(Sim *s) {
    const int64_t raw = (int64_t)llround(s->position_deg * 10.0);
    const int16_t native = s->native_moving_override && s->applied[2]
        ? (int16_t)((int)s->native_moving_override * (s->velocity[2] < 0 ? -1 : 1))
        : (int16_t)lround(s->velocity[2]);
    s->feedback = (XT_Sample){true, true, raw < 0,
        (uint32_t)(raw < 0 ? -raw : raw), s->now, s->now, native};
    ++s->position_frames;
    XO_Update(&s->observer, s->feedback.position_mag, s->feedback.position_negative, s->now);
    ++s->observer_updates;
    if (s->applied[2]) {
        int threshold = 3 * abs(s->applied[2]) + 10;
        if (threshold < 40) threshold = 40;
        if (threshold > 100) threshold = 100;
        if (abs(native) > 100) adapter_fault(s, FAULT_NATIVE_SPEED, XT_OK);
        else if (s->observer.valid && abs(s->observer.rpm10) > threshold)
            adapter_fault(s, FAULT_POSITION_SPEED, XT_OK);
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
        if (!s->stop_wait[axis] || s->hold_proof[axis]) continue;
        if (lround(s->velocity[axis]) != 0) s->zero_samples[axis] = 0;
        else if ((uint32_t)(s->now - s->zero_at[axis]) >= 100u) {
            if (s->zero_samples[axis] < 2) ++s->zero_samples[axis];
            if (s->zero_samples[axis] >= 2) s->proof[axis] = true;
        }
    }
}

static void init(Sim *s, uint32_t start, double gain, double tau_ms, int direction) {
    memset(s, 0, sizeof *s);
    s->start = s->now = start;
    s->gain = gain; s->tau_ms = tau_ms; s->direction = direction;
    s->renew = s->feedback_enabled = true;
    s->proof[0] = s->proof[1] = s->proof[2] = true;
    publish_feedback(s);
    PV_Init(&s->pv, output, s);
    CHECK(PV_Arm(&s->pv, start, 7));
}

static void step(Sim *s) {
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double goal = axis == 2
            ? (s->stuck ? 0 : s->applied[axis] * s->gain * s->direction)
            : s->applied[axis];
        const double before = s->velocity[axis];
        double integrated;
        if (s->tau_ms > 0) {
            const double decay = exp(-10.0 / s->tau_ms);
            s->velocity[axis] = goal + (before - goal) * decay;
            integrated = goal * 10.0 + (before - goal) * s->tau_ms * (1 - decay);
        } else {
            s->velocity[axis] = goal;
            integrated = goal * 10.0;
        }
        if (axis == 2) s->position_deg += integrated * .0006;
    }
    s->elapsed += 10;
    s->now = s->start + s->elapsed;
    if (s->feedback_enabled && s->elapsed % 70u == 0u) publish_feedback(s);
    if (s->renew && s->elapsed % 40u == 0u && s->pv.armed)
        CHECK(PV_Command(&s->pv, ++s->sequence, s->target, s->now));
    PV_Poll(&s->pv, s->now, s->adapter_fault ? 0 : 7, stopped(s));
    CHECK(s->observer_updates == s->position_frames);
    CHECK(s->premature_restart == 0);
}

static void run(Sim *s, unsigned milliseconds) {
    for (unsigned ms = 0; ms < milliseconds; ms += 10) step(s);
}

static void check_stopped(const Sim *s) {
    for (unsigned axis = 0; axis < 3; ++axis) CHECK(s->applied[axis] == 0);
    CHECK(!s->pv.active); CHECK(!s->pv.pending_stop);
}

static void test_nominal_gains_release_and_wrap(void) {
    const double gains[] = {.8, 1.0, 1.2};
    const double taus[] = {0, 40, 100};
    for (unsigned g = 0; g < 3; ++g) {
        for (unsigned t = 0; t < 3; ++t) {
            for (int direction = -1; direction <= 1; direction += 2) {
                Sim s;
                init(&s, direction < 0 ? UINT32_MAX - 999u : 1000u, gains[g], taus[t], direction);
                s.target[0] = 60; s.target[1] = -30; s.target[2] = 160;
                run(&s, 3000);
                CHECK(!s.adapter_fault); CHECK(!s.pv.fault); CHECK(s.pv.active == 7);
                CHECK(s.applied[0] > 55); CHECK(s.applied[1] < -25);
                CHECK(s.applied[2] > 0); CHECK(s.observer.valid);
                CHECK(s.observer.rpm10 * direction >= 13);
                CHECK(s.observer.rpm10 * direction <= 19);
                s.target[1] = 0; /* One key released; other axes keep running. */
                run(&s, 2500);
                CHECK(s.pv.active == 5); CHECK(s.applied[1] == 0);
                CHECK(s.applied[0] > 55); CHECK(s.applied[2] > 0);
                s.target[2] = 0; /* ID6 released independently. */
                run(&s, 2500);
                CHECK(s.pv.active == 1); CHECK(s.applied[2] == 0);
                CHECK(!s.tracker.active); CHECK(s.applied[0] > 55);
                s.target[0] = 0;
                run(&s, 2500);
                check_stopped(&s); CHECK(!s.adapter_fault); CHECK(!s.pv.fault);
                CHECK(s.nonzero_calls[0] > 0); CHECK(s.nonzero_calls[1] > 0);
                CHECK(s.nonzero_calls[2] > 0);
                /* Restart all three, then release all keys together. */
                s.target[0] = -60; s.target[1] = 30; s.target[2] = -160;
                run(&s, 2500);
                CHECK(s.pv.active == 7); CHECK(s.applied[2] < 0);
                memset(s.target, 0, sizeof s.target);
                run(&s, 2500);
                check_stopped(&s); CHECK(!s.adapter_fault); CHECK(!s.pv.fault);
                printf("MODEL gain=%.1f tau_ms=%.0f physical_sign=%d elapsed_ms=%u OK\n",
                       gains[g], taus[t], direction, s.elapsed);
            }
        }
    }
}

static void test_reversal_requires_new_stop_proof(void) {
    Sim s;
    init(&s, 1000, 1, 40, 1);
    s.target[0] = 60; s.target[1] = -30; s.target[2] = 160;
    run(&s, 2000);
    s.hold_proof[2] = true;
    s.target[2] = -160;
    run(&s, 2500);
    CHECK(!s.pv.fault); CHECK(!s.adapter_fault);
    CHECK(s.pv.phase[2] == 2); CHECK(s.applied[2] == 0);
    CHECK(!s.proof[2]); CHECK(s.applied[0] > 55); CHECK(s.applied[1] < -25);
    const unsigned calls = s.nonzero_calls[2];
    run(&s, 1000);
    CHECK(s.nonzero_calls[2] == calls); CHECK(s.applied[2] == 0);
    s.hold_proof[2] = false;
    run(&s, 2000);
    CHECK(s.proof[2] || !s.stop_wait[2]);
    CHECK(s.applied[2] < 0); CHECK(s.nonzero_calls[2] > calls);
    CHECK(!s.adapter_fault); CHECK(!s.pv.fault);
}

static void test_lease_expiry_stops_all_axes(void) {
    Sim s;
    init(&s, UINT32_MAX - 1000u, 1, 40, 1);
    s.target[0] = 60; s.target[1] = -30; s.target[2] = 160;
    run(&s, 2000);
    const uint32_t last = s.pv.last_command;
    s.renew = false;
    while (!s.pv.fault && (uint32_t)(s.now - last) < 200u) step(&s);
    CHECK((uint32_t)(s.now - last) == 150u);
    CHECK(s.pv.fault); CHECK(!s.pv.armed); CHECK(!s.adapter_fault);
    check_stopped(&s); CHECK(!s.tracker.active);
    printf("INJECTION lease_expired: last_command_age_ms=%u\n", (uint32_t)(s.now - last));
}

static void test_feedback_loss_faults_and_stops_other_axes(void) {
    Sim s;
    init(&s, 1000, 1, 40, 1);
    s.target[0] = 60; s.target[1] = -30; s.target[2] = 160;
    run(&s, 2100);
    const uint32_t last = s.feedback.position_at;
    const unsigned frames = s.position_frames;
    s.feedback_enabled = false;
    while (!s.adapter_fault && (uint32_t)(s.now - last) < 400u) step(&s);
    CHECK(s.adapter_fault); CHECK(s.fault_kind == FAULT_TRACKER);
    CHECK(s.tracker_fault == XT_STALE); CHECK(s.applied[2] == 0);
    CHECK((uint32_t)(s.fault_at - last) >= 300u);
    CHECK((uint32_t)(s.fault_at - last) <= 360u);
    CHECK(s.position_frames == frames); CHECK(s.observer_updates == frames);
    step(&s);
    CHECK(s.pv.fault); CHECK(!s.pv.armed); check_stopped(&s);
    printf("INJECTION feedback_lost: last_frame_age_ms=%u other_axes_stopped_after_ms=%u\n",
           (uint32_t)(s.fault_at - last), (uint32_t)(s.now - s.fault_at));
}

static void test_stalled_plant_trips_six_degree_error(void) {
    Sim s;
    init(&s, 1000, 1, 0, -1);
    s.target[0] = 60; s.target[1] = -30; s.target[2] = 160;
    run(&s, 2000);
    s.stuck = true;
    const uint32_t injected = s.now;
    while (!s.adapter_fault && (uint32_t)(s.now - injected) < 2000u) step(&s);
    CHECK(s.adapter_fault); CHECK(s.fault_kind == FAULT_TRACKER);
    CHECK(s.tracker_fault == XT_TRACKING_ERROR);
    CHECK(fabsf(s.error_at_fault) > 6.0f); CHECK(s.applied[2] == 0);
    CHECK((uint32_t)(s.fault_at - injected) < 1500u);
    step(&s); CHECK(s.pv.fault); check_stopped(&s);
    printf("INJECTION stalled: detected_after_ms=%u error_deg=%.4f\n",
           (uint32_t)(s.fault_at - injected), s.error_at_fault);
}

static void test_native_impulses_and_absolute_hard_stop(void) {
    Sim s;
    init(&s, 1000, 1, 40, 1);
    s.native_moving_override = 64; /* Position speed remains approximately 1.6RPM. */
    s.target[0] = 60; s.target[1] = -30; s.target[2] = 160;
    run(&s, 3000);
    CHECK(!s.adapter_fault); CHECK(!s.pv.fault); CHECK(s.pv.active == 7);
    CHECK(s.observer.rpm10 >= 13 && s.observer.rpm10 <= 19);
    s.native_moving_override = 101;
    run(&s, 80);
    CHECK(s.adapter_fault); CHECK(s.fault_kind == FAULT_NATIVE_SPEED);
    CHECK(s.pv.fault); check_stopped(&s);
}

static void test_position_window_detects_real_runaway(void) {
    Sim s;
    init(&s, 1000, 1, 0, 1);
    s.target[0] = 60; s.target[1] = -30; s.target[2] = 160;
    run(&s, 2000);
    /* 6x physical gain and misleading native reports: window protection must
     * still detect the displacement speed before the 6 degree fallback. */
    s.gain = 6;
    s.native_moving_override = 16;
    const uint32_t injected = s.now;
    while (!s.adapter_fault && (uint32_t)(s.now - injected) < 1000u) step(&s);
    CHECK(s.adapter_fault); CHECK(s.fault_kind == FAULT_POSITION_SPEED);
    CHECK(s.applied[2] == 0); CHECK((uint32_t)(s.fault_at - injected) <= 500u);
    step(&s); CHECK(s.pv.fault); check_stopped(&s);
    printf("INJECTION runaway: detected_after_ms=%u\n", (uint32_t)(s.fault_at - injected));
}

int main(void) {
    test_nominal_gains_release_and_wrap();
    test_reversal_requires_new_stop_proof();
    test_lease_expiry_stops_all_axes();
    test_feedback_loss_faults_and_stops_other_axes();
    test_stalled_plant_trips_six_degree_error();
    test_native_impulses_and_absolute_hard_stop();
    test_position_window_detects_real_runaway();
    printf("x_host_integration: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}

#include "yaw_breakaway_probe.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(expr) do { ++checks; if (!(expr)) { ++failures; \
    printf("FAIL %s:%d: %s\n", __func__, __LINE__, #expr); } } while (0)
#define NEAR(a,b) CHECK(fabsf((a)-(b)) < 0.000001f)

static void test_reset_and_rejected_start(void) {
    YB_State s = {YB_FAULT, YB_REASON_TIME, 11, 22, 3, .2f, -1};
    YB_Reset(&s);
    CHECK(s.status == YB_IDLE); CHECK(s.reason == YB_REASON_NONE);
    CHECK(s.start_ms == 0); CHECK(s.last_ms == 0);
    CHECK(s.start_position == 0); CHECK(s.cap_nm == 0); CHECK(s.sign == 0);
    const float caps[] = {0, .00999f, .30001f, NAN, INFINITY, -INFINITY};
    for (unsigned i = 0; i < sizeof caps / sizeof caps[0]; ++i) {
        const YB_State before = s;
        CHECK(!YB_Start(&s, 100, 0, 1, caps[i]));
        CHECK(memcmp(&before, &s, sizeof s) == 0);
    }
    CHECK(!YB_Start(&s, 100, NAN, 1, .1f));
    CHECK(!YB_Start(&s, 100, INFINITY, 1, .1f));
    CHECK(!YB_Start(&s, 100, 0, 0, .1f));
    CHECK(!YB_Start(&s, 100, 0, 2, .1f));
    CHECK(s.status == YB_IDLE);
}

static void test_quintic_clock_sign_and_timeout(void) {
    const float caps[] = {.01f, .1f, .3f};
    for (unsigned c = 0; c < 3; ++c) {
        for (int sign = -1; sign <= 1; sign += 2) {
            YB_State s = {0};
            CHECK(YB_Start(&s, 1000, 12, sign, caps[c]));
            CHECK(s.status == YB_ACTIVE); CHECK(s.start_ms == 1000);
            float previous = 0;
            for (uint32_t dt = 0; dt < 800; dt += 10) {
                const float output = YB_Update(&s, 1000 + dt, 12, 0);
                const float u = (float)dt / 800;
                const float expected = caps[c] * u*u*u * (10 + u*(-15 + 6*u));
                NEAR(output, sign * expected);
                CHECK(output * sign >= previous - .000001f);
                CHECK(output * sign <= caps[c]);
                CHECK(s.status == YB_ACTIVE); CHECK(s.reason == YB_REASON_NONE);
                CHECK(s.start_ms == 1000); CHECK(s.last_ms == 1000 + dt);
                const YB_State before = s;
                CHECK(!YB_Start(&s, 99999, -50, -sign, .3f));
                CHECK(memcmp(&before, &s, sizeof s) == 0);
                previous = output * sign;
            }
            CHECK(previous > caps[c] * .999f);
            NEAR(YB_Update(&s, 1800, 12, 0), 0);
            CHECK(s.status == YB_DONE_TIMEOUT); CHECK(s.reason == YB_REASON_TIMEOUT);
            NEAR(YB_Update(&s, 1800, NAN, NAN), 0);
            CHECK(s.status == YB_DONE_TIMEOUT);
            CHECK(!YB_Start(&s, 1801, 12, sign, caps[c]));
            YB_Reset(&s); CHECK(YB_Start(&s, 1801, 12, sign, caps[c]));
        }
    }
}

static void test_movement_thresholds_and_hard_priority(void) {
    const float positions[] = {.001499f, .0015f, -.0015f, .00999f, .01f, -.01f};
    const YB_Status statuses[] = {YB_ACTIVE, YB_DONE_MOVEMENT, YB_DONE_MOVEMENT,
        YB_DONE_MOVEMENT, YB_FAULT, YB_FAULT};
    for (unsigned i = 0; i < 6; ++i) {
        YB_State s = {0};
        CHECK(YB_Start(&s, 0, 0, 1, .1f));
        const float out = YB_Update(&s, 20, positions[i], 0);
        CHECK(s.status == statuses[i]);
        if (i) NEAR(out, 0);
        if (i >= 4) CHECK(s.reason == YB_REASON_TRAVEL);
        else if (i) CHECK(s.reason == YB_REASON_POSITION_MOVEMENT);
    }
    const float velocities[] = {.01999f, .02f, -.02f, .15f, -.15f, .15001f, -.15001f};
    for (unsigned i = 0; i < 7; ++i) {
        YB_State s = {0};
        CHECK(YB_Start(&s, 0, 0, -1, .3f));
        const float out = YB_Update(&s, 20, 0, velocities[i]);
        CHECK(s.status == (i == 0 ? YB_ACTIVE : (i < 5 ? YB_DONE_MOVEMENT : YB_FAULT)));
        if (i) NEAR(out, 0);
        if (i >= 5) CHECK(s.reason == YB_REASON_OVERSPEED);
        else if (i) CHECK(s.reason == YB_REASON_VELOCITY_MOVEMENT);
    }
    YB_State s = {0};
    CHECK(YB_Start(&s, 0, 0, 1, .1f));
    NEAR(YB_Update(&s, 20, .002f, .16f), 0);
    CHECK(s.status == YB_FAULT); CHECK(s.reason == YB_REASON_OVERSPEED);
}

static void test_nonfinite_feedback_and_difference(void) {
    const float bad[] = {NAN, INFINITY, -INFINITY};
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned velocity = 0; velocity < 2; ++velocity) {
            YB_State s = {0};
            CHECK(YB_Start(&s, 100, 0, 1, .1f));
            NEAR(YB_Update(&s, 110, velocity ? 0 : bad[i], velocity ? bad[i] : 0), 0);
            CHECK(s.status == YB_FAULT); CHECK(s.reason == YB_REASON_NONFINITE);
        }
    }
    YB_State s = {0};
    CHECK(YB_Start(&s, 0, -FLT_MAX, 1, .1f));
    NEAR(YB_Update(&s, 10, FLT_MAX, 0), 0);
    CHECK(s.status == YB_FAULT); CHECK(s.reason == YB_REASON_TRAVEL);
}

static void test_time_gap_backwards_future_and_wrap(void) {
    const uint32_t gaps[] = {0, 30, 31, UINT32_MAX, 0x80000000u};
    for (unsigned i = 0; i < 5; ++i) {
        YB_State s = {0};
        CHECK(YB_Start(&s, 1000, 0, 1, .1f));
        const float out = YB_Update(&s, 1000 + gaps[i], 0, 0);
        CHECK(s.status == (i < 2 ? YB_ACTIVE : YB_FAULT));
        if (i >= 2) { NEAR(out, 0); CHECK(s.reason == YB_REASON_TIME); }
    }
    YB_State s = {0};
    CHECK(YB_Start(&s, UINT32_MAX - 9u, 0, 1, .1f));
    NEAR(YB_Update(&s, 0, 0, 0), .1f * .0000191650390625f);
    CHECK(s.status == YB_ACTIVE); CHECK(s.start_ms == UINT32_MAX - 9u);
    for (uint32_t dt = 20; dt <= 800; dt += 10)
        (void)YB_Update(&s, UINT32_MAX - 9u + dt, 0, 0);
    CHECK(s.status == YB_DONE_TIMEOUT);
    /* Even valid movement cannot hide an invalid scheduling gap. */
    YB_Reset(&s); CHECK(YB_Start(&s, 0, 0, 1, .1f));
    NEAR(YB_Update(&s, 31, .002f, .03f), 0);
    CHECK(s.status == YB_FAULT); CHECK(s.reason == YB_REASON_TIME);
}

static void test_final_millisecond_and_guard_priority_at_timeout(void) {
    for (unsigned scenario = 0; scenario < 3; ++scenario) {
        YB_State s = {0};
        CHECK(YB_Start(&s, 1000, 0, 1, .1f));
        for (uint32_t dt = 10; dt <= 790; dt += 10)
            (void)YB_Update(&s, 1000 + dt, 0, 0);
        const float out = YB_Update(&s, 1799, 0, 0);
        CHECK(out > .09999f && out <= .1f); CHECK(s.status == YB_ACTIVE);
        NEAR(YB_Update(&s, 1799, 0, 0), out); /* Same tick after motion has begun. */
        NEAR(YB_Update(&s, 1800, scenario == 1 ? .01f : 0,
                       scenario == 2 ? .15001f : 0), 0);
        CHECK(s.status == (scenario ? YB_FAULT : YB_DONE_TIMEOUT));
        if (scenario == 1) CHECK(s.reason == YB_REASON_TRAVEL);
        if (scenario == 2) CHECK(s.reason == YB_REASON_OVERSPEED);
        const YB_Status terminal = s.status;
        const YB_Reason reason = s.reason;
        YB_Stop(&s); CHECK(s.status == terminal); CHECK(s.reason == reason);
    }
}

static void test_stop_and_all_terminal_states_stay_zero(void) {
    const YB_Status terminal[] = {YB_DONE_MOVEMENT, YB_DONE_TIMEOUT, YB_STOPPED, YB_FAULT};
    for (unsigned i = 0; i < 4; ++i) {
        YB_State s = {terminal[i], YB_REASON_STOP, 10, 20, 0, .1f, 1};
        for (unsigned j = 0; j < 5; ++j) {
            NEAR(YB_Update(&s, 30 + j, 0, 0), 0);
            CHECK(s.status == terminal[i]);
            CHECK(!YB_Start(&s, 30 + j, 0, 1, .1f));
            CHECK(s.start_ms == 10); CHECK(s.last_ms == 20);
        }
    }
    YB_State s = {0};
    NEAR(YB_Update(&s, 0, NAN, NAN), 0); CHECK(s.status == YB_IDLE);
    CHECK(YB_Start(&s, 0, 0, 1, .1f));
    YB_Stop(&s); CHECK(s.status == YB_STOPPED); CHECK(s.reason == YB_REASON_STOP);
    NEAR(YB_Update(&s, 100, 0, 0), 0); CHECK(!YB_Start(&s, 100, 0, 1, .1f));
    YB_Reset(&s); YB_Stop(&s); CHECK(s.status == YB_STOPPED);
    CHECK(!YB_Start(&s, 100, 0, 1, .1f));
}

int main(void) {
    test_reset_and_rejected_start();
    test_quintic_clock_sign_and_timeout();
    test_movement_thresholds_and_hard_priority();
    test_nonfinite_feedback_and_difference();
    test_time_gap_backwards_future_and_wrap();
    test_final_millisecond_and_guard_priority_at_timeout();
    test_stop_and_all_terminal_states_stay_zero();
    printf("yaw_breakaway_probe: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}

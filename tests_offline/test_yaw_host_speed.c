#include "yaw_host_speed.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(expr) do { ++checks; if (!(expr)) { ++failures; \
    printf("FAIL %s:%d: %s\n", __func__, __LINE__, #expr); } } while (0)
#define NEAR(a,b,tolerance) CHECK(fabsf((float)(a)-(float)(b)) <= (tolerance))
#define LSB (20.0f/4095.0f)

static void ready_at(YV_State *s, uint32_t first, float cap) {
    YV_Reset(s);
    CHECK(YV_Start(s, first, 0, cap));
    for (unsigned i = 0; i < 5; ++i) {
        const uint32_t at = first + i*10u;
        CHECK(YV_PushFeedback(s, at, 0, 0));
        NEAR(YV_Update(s, at, 0), 0, 0);
    }
    CHECK(s->ready); CHECK(s->window_count == 5);
    CHECK(s->window_span_ms == 40); CHECK(s->window_age_ms == 0);
}

static void test_reset_start_stop_and_terminals(void) {
    YV_State s = {0};
    s.status = YV_FAULT; s.reason = YV_REASON_COMMIT; s.integral_nm = .2f;
    YV_Reset(&s);
    CHECK(s.status == YV_IDLE); CHECK(s.reason == YV_REASON_NONE);
    CHECK(!s.ready); CHECK(s.integral_nm == 0); CHECK(s.window_count == 0);
    const float caps[] = {.04999f, .30001f, NAN, INFINITY};
    for (unsigned i = 0; i < 4; ++i) {
        const YV_State before = s;
        CHECK(!YV_Start(&s, 123, 0, caps[i])); CHECK(memcmp(&s, &before, sizeof s) == 0);
    }
    CHECK(!YV_Start(&s, 123, NAN, .2f));
    CHECK(YV_Start(&s, 123, 1, .2f));
    const YV_State before = s;
    CHECK(!YV_Start(&s, 999, 2, .3f)); CHECK(memcmp(&s, &before, sizeof s) == 0);
    YV_Stop(&s); CHECK(s.status == YV_STOPPED); CHECK(s.reason == YV_REASON_STOP);
    CHECK(s.integral_nm == 0); NEAR(YV_Update(&s, 999, .1f), 0, 0);
    CHECK(!YV_Start(&s, 1000, 0, .2f)); CHECK(!YV_PushFeedback(&s, 1000, 0, 0));
    YV_Reset(&s); CHECK(YV_Start(&s, 1000, 0, .3f));
}

static void test_window_counts_span_age_duplicate_and_stale(void) {
    YV_State s = {0};
    CHECK(YV_Start(&s, 0, 0, .2f));
    for (unsigned i = 0; i < 5; ++i) {
        CHECK(YV_PushFeedback(&s, i, (float)i*.0001f, 0));
        NEAR(YV_Update(&s, i, .1f), 0, 0);
        CHECK(!s.ready); CHECK(s.integral_nm == 0);
        CHECK(s.window_count == i+1);
    }
    CHECK(s.window_span_ms == 4);
    const uint32_t times[] = {14, 22, 30, 37, 44};
    for (unsigned i = 0; i < 5; ++i) {
        CHECK(YV_PushFeedback(&s, times[i], 0, 0));
        (void)YV_Update(&s, times[i], .1f);
    }
    CHECK(s.ready); CHECK(s.window_span_ms == 30);
    CHECK(YV_PushFeedback(&s, 44, .001f, 0));
    CHECK(s.window_count == 5); CHECK(s.position[4] == .001f);
    (void)YV_Update(&s, 44, .1f); CHECK(s.ready);
    (void)YV_Update(&s, 64, .1f); CHECK(s.ready); CHECK(s.window_age_ms == 20);
    (void)YV_Update(&s, 74, .1f); CHECK(s.ready); CHECK(s.window_age_ms == 30);
    NEAR(YV_Update(&s, 75, .1f), 0, 0);
    CHECK(!s.ready); CHECK(s.integral_nm == 0); CHECK(s.status == YV_ACTIVE);
    /* Five points with an old first point remain ineligible even if newest is fresh. */
    YV_Reset(&s); CHECK(YV_Start(&s, 0, 0, .2f));
    for (unsigned i = 0; i < 5; ++i) {
        CHECK(YV_PushFeedback(&s, i*20u, 0, 0));
        NEAR(YV_Update(&s, i*20u, .1f), 0, 0);
    }
    CHECK(s.window_span_ms == 80); CHECK(!s.ready);
}

static void test_constant_and_signed_velocity_quantization(void) {
    const float quantum = 25.0f/65535.0f;
    for (int sign = -1; sign <= 1; sign += 2) {
        YV_State s = {0};
        CHECK(YV_Start(&s, 1000, 0, .2f));
        for (unsigned i = 0; i < 300; ++i) {
            const float p = roundf((float)sign*.08f*(float)i*.01f/quantum)*quantum;
            CHECK(YV_PushFeedback(&s, 1000+i*10u, p, sign*.08f));
            const float torque = YV_Update(&s, 1000+i*10u, sign*.08f);
            CHECK(fabsf(torque) <= .2f);
            CHECK(YV_Commit(&s, torque));
            if (i >= 4) {
                CHECK(s.ready); NEAR(s.est_velocity, sign*.08f, .01f);
            } else { CHECK(!s.ready); CHECK(torque == 0); }
        }
        /* Quantized constant position cannot become false velocity. */
        ready_at(&s, 1000, .2f);
        for (unsigned i = 5; i < 100; ++i) {
            CHECK(YV_PushFeedback(&s, 1000+i*10u, 0, 0));
            (void)YV_Update(&s, 1000+i*10u, 0);
            NEAR(s.est_velocity, 0, 0); CHECK(s.output_nm == 0);
        }
    }
}

static void test_raw_speed_priority_finite_and_reference(void) {
    const float bad[] = {NAN, INFINITY, -INFINITY};
    for (unsigned i = 0; i < 3; ++i) {
        YV_State s = {0};
        CHECK(YV_Start(&s, 0, 0, .2f));
        CHECK(!YV_PushFeedback(&s, 0, bad[i], 0));
        CHECK(s.status == YV_FAULT); CHECK(s.reason == YV_REASON_NONFINITE);
        YV_Reset(&s); CHECK(YV_Start(&s, 0, 0, .2f));
        CHECK(!YV_PushFeedback(&s, 0, 0, bad[i]));
        CHECK(s.status == YV_FAULT); CHECK(s.reason == YV_REASON_NONFINITE);
        ready_at(&s, 0, .2f); NEAR(YV_Update(&s, 40, bad[i]), 0, 0);
        CHECK(s.status == YV_FAULT); CHECK(s.reason == YV_REASON_NONFINITE);
    }
    for (int sign = -1; sign <= 1; sign += 2) {
        YV_State s = {0};
        CHECK(YV_Start(&s, 0, 0, .2f));
        CHECK(YV_PushFeedback(&s, 0, 0, sign*.15f));
        /* Duplicate and backwards timestamps cannot hide excessive raw speed. */
        CHECK(!YV_PushFeedback(&s, UINT32_MAX, 0, sign*.15001f));
        CHECK(s.reason == YV_REASON_RAW_SPEED); CHECK(s.status == YV_FAULT);
        NEAR(YV_Update(&s, 1, 0), 0, 0); CHECK(s.integral_nm == 0);
        ready_at(&s, 0, .2f); NEAR(YV_Update(&s, 40, sign*.10001f), 0, 0);
        CHECK(s.reason == YV_REASON_REFERENCE); CHECK(s.status == YV_FAULT);
    }
}

static void test_clocks_wrap_future_and_same_tick(void) {
    const uint32_t bad_gaps[] = {31, UINT32_MAX, 0x80000000u};
    for (unsigned i = 0; i < 3; ++i) {
        YV_State s = {0};
        ready_at(&s, 1000, .2f);
        NEAR(YV_Update(&s, 1040+bad_gaps[i], .1f), 0, 0);
        CHECK(s.reason == YV_REASON_CONTROL_TIME); CHECK(s.status == YV_FAULT);
        ready_at(&s, 1000, .2f);
        CHECK(!YV_PushFeedback(&s, 1040+bad_gaps[i], 0, 0));
        CHECK(s.reason == YV_REASON_FEEDBACK_TIME); CHECK(s.status == YV_FAULT);
    }
    YV_State s = {0};
    ready_at(&s, UINT32_MAX-19u, .2f);
    CHECK(s.status == YV_ACTIVE); CHECK(s.ready);
    CHECK(YV_PushFeedback(&s, 30, 0, 0));
    const float out = YV_Update(&s, 30, .1f);
    NEAR(out, .004f, .000001f); CHECK(YV_Commit(&s, out));
    const float integral = s.integral_nm;
    NEAR(YV_Update(&s, 30, .1f), out, .000001f);
    NEAR(s.integral_nm, integral, 0);
    /* A feedback timestamp ahead of control now is invalid, not fresh. */
    ready_at(&s, 1000, .2f);
    CHECK(YV_PushFeedback(&s, 1050, 0, 0));
    NEAR(YV_Update(&s, 1049, .1f), 0, 0);
    CHECK(s.reason == YV_REASON_FEEDBACK_TIME); CHECK(s.status == YV_FAULT);
    /* 30ms scheduling and feedback gaps are permitted, but long history isn't ready. */
    ready_at(&s, 1000, .2f);
    CHECK(YV_PushFeedback(&s, 1070, 0, 0));
    (void)YV_Update(&s, 1070, .1f); CHECK(s.status == YV_ACTIVE); CHECK(s.ready);
}

static void test_amplitude_slew_antiwindup_and_unwind(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        YV_State s = {0};
        ready_at(&s, 1000, .05f);
        float previous = 0;
        for (unsigned i = 5; i < 205; ++i) {
            CHECK(YV_PushFeedback(&s, 1000+i*10u, 0, 0));
            const float out = YV_Update(&s, 1000+i*10u, sign*.1f);
            CHECK(fabsf(out) <= .05f); CHECK((out-previous)*sign <= .004001f);
            CHECK(s.limited_flags & YV_LIMIT_AMPLITUDE);
            NEAR(s.integral_nm, 0, .000001f); /* Error pushes amplitude deeper. */
            CHECK(YV_Commit(&s, out)); previous = out;
        }
        /* Higher cap still must not integrate while the rise slew is binding. */
        ready_at(&s, 1000, .3f);
        CHECK(YV_PushFeedback(&s, 1050, 0, 0));
        const float out = YV_Update(&s, 1050, sign*.1f);
        NEAR(out, sign*.004f, .000001f); NEAR(s.integral_nm, 0, .000001f);
        CHECK(s.limited_flags & YV_LIMIT_SLEW);
        CHECK(YV_Commit(&s, out));
        /* Preload a valid integral to exercise reverse-error unwind while the
         * output remains limited. This is a state invariant test, not a plant. */
        s.integral_nm = sign*.20f;
        CHECK(YV_PushFeedback(&s, 1060, sign*.004f, sign*.14f));
        (void)YV_Update(&s, 1060, sign*.003f);
        CHECK(s.integral_nm*sign < .20f); CHECK(s.integral_nm*sign > .19f);
        CHECK(fabsf(s.integral_nm) <= .30f);
    }
}

static void test_committed_quantization_and_nearzero_reversal(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        YV_State s = {0};
        ready_at(&s, 1000, .2f);
        float applied = 0;
        for (unsigned i = 5; i < 80; ++i) {
            CHECK(YV_PushFeedback(&s, 1000+i*10u, 0, 0));
            const float out = YV_Update(&s, 1000+i*10u, sign*.1f);
            CHECK(fabsf(out-applied) <= .020001f);
            /* MIT range[-10,10], 12-bit torque; floor encoding is allowed. */
            const int packed = (int)((out+10.0f)*4095.0f/20.0f);
            applied = (float)packed*20.0f/4095.0f-10.0f;
            CHECK(YV_Commit(&s, applied)); NEAR(s.committed_nm, applied, 0);
            CHECK(s.status == YV_ACTIVE); CHECK(fabsf(s.integral_nm) <= .30f);
        }
        NEAR(YV_Update(&s, 1790, sign*.002999f), 0, 0);
        NEAR(s.integral_nm, 0, 0);
        CHECK(YV_Commit(&s, 0));
        NEAR(YV_Update(&s, 1790, -sign*.003f), 0, 0);
        CHECK(s.status == YV_FAULT); CHECK(s.reason == YV_REASON_REVERSAL);
        CHECK(!YV_Start(&s, 1800, 0, .2f));
    }
    YV_State s = {0};
    ready_at(&s, 1000, .2f);
    CHECK(!YV_Commit(&s, .02f)); CHECK(s.status == YV_FAULT); CHECK(s.reason == YV_REASON_COMMIT);
    ready_at(&s, 1000, .2f);
    CHECK(!YV_Commit(&s, NAN)); CHECK(s.reason == YV_REASON_NONFINITE);
}

static void test_exact_reference_boundaries_extreme_positions_and_commit_baseline(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        YV_State s = {0};
        ready_at(&s, 1000, .2f);
        CHECK(YV_PushFeedback(&s, 1050, 0, 0));
        NEAR(YV_Update(&s, 1050, sign*.1f), sign*.004f, .000001f);
        CHECK(s.status == YV_ACTIVE);
        CHECK(YV_Commit(&s, sign*.008f)); /* Within one expected wire LSB. */
        CHECK(YV_PushFeedback(&s, 1060, 0, 0));
        NEAR(YV_Update(&s, 1060, sign*.1f), sign*.012f, .000001f);
        CHECK(s.status == YV_ACTIVE);
        NEAR(YV_Update(&s, 1060, sign*nextafterf(.1f, INFINITY)), 0, 0);
        CHECK(s.reason == YV_REASON_REFERENCE);
        ready_at(&s, 1000, .2f);
        NEAR(YV_Update(&s, 1040, sign*.001f), 0, 0);
        CHECK(s.direction == sign);
        NEAR(YV_Update(&s, 1040, -sign*.001f), 0, 0);
        CHECK(s.status == YV_FAULT); CHECK(s.reason == YV_REASON_REVERSAL);
    }
    YV_State s = {0};
    CHECK(YV_Start(&s, 0, -FLT_MAX, .2f));
    for (unsigned i = 0; i < 4; ++i) {
        CHECK(YV_PushFeedback(&s, i*10u, -FLT_MAX, 0));
        (void)YV_Update(&s, i*10u, 0);
    }
    CHECK(!YV_PushFeedback(&s, 40, FLT_MAX, 0));
    CHECK(s.status == YV_FAULT); CHECK(s.reason == YV_REASON_NONFINITE);
    NEAR(YV_Update(&s, 40, .1f), 0, 0);
    /* A large finite constant offset must not damage relative-position LSQ. */
    YV_Reset(&s); CHECK(YV_Start(&s, 0, 100000, .2f));
    for (unsigned i = 0; i < 5; ++i) {
        CHECK(YV_PushFeedback(&s, i*10u, 100000, 0));
        NEAR(YV_Update(&s, i*10u, 0), 0, 0);
    }
    CHECK(s.ready); CHECK(s.est_velocity == 0);
}

static float mit_nearest_roundtrip(float requested) {
    const long packed = lround(((double)requested + 10.0)*4095.0/20.0);
    return (float)((double)packed*20.0/4095.0 - 10.0);
}

static void test_quantized_slew_cumulative_rate_and_sub_lsb_progress(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        YV_State s = {0};
        ready_at(&s, 1000, .3f);
        float maximum_excess = 0;
        for (unsigned tick = 1; tick <= 100; ++tick) {
            const uint32_t at = 1040u + tick*10u;
            CHECK(YV_PushFeedback(&s, at, 0, 0));
            const float request = YV_Update(&s, at, sign*.1f);
            const float actual = mit_nearest_roundtrip(request);
            CHECK(YV_Commit(&s, actual)); CHECK(s.status == YV_ACTIVE);
            const float nominal_upper = fminf(.3f, .4f*(float)tick*.01f);
            const float excess = actual*sign - nominal_upper;
            maximum_excess = fmaxf(maximum_excess, excess);
            /* One-frame jumps may exceed4mNm; accumulated trajectory may not
             * outrun the nominal .4Nm/s envelope by more than one MIT LSB. */
            CHECK(excess <= LSB + .000003f);
        }
        printf("QUANTIZED_SLEW sign=%d ticks=100 max_excess_nm=%.7f\n", sign, maximum_excess);

        ready_at(&s, 2000, .05f);
        for (unsigned tick = 1; tick <= 100; ++tick) {
            const uint32_t at = 2040u + tick;
            if (tick%10u == 0) CHECK(YV_PushFeedback(&s, at, 0, 0));
            const float request = YV_Update(&s, at, sign*.1f);
            const float actual = mit_nearest_roundtrip(request);
            CHECK(YV_Commit(&s, actual)); CHECK(s.status == YV_ACTIVE);
            const float nominal = .4f*(float)tick*.001f;
            CHECK(actual*sign <= nominal + LSB + .000003f);
            if (tick == 100) {
                /* .4mNm/update is below half an LSB and must accumulate. */
                CHECK(actual*sign >= nominal - LSB - .000003f);
                printf("SUB_LSB_SLEW sign=%d ticks=100 actual_nm=%.7f nominal_nm=%.7f\n",
                       sign, actual, sign*nominal);
            }
        }
    }
}

int main(void) {
    test_reset_start_stop_and_terminals();
    test_window_counts_span_age_duplicate_and_stale();
    test_constant_and_signed_velocity_quantization();
    test_raw_speed_priority_finite_and_reference();
    test_clocks_wrap_future_and_same_tick();
    test_amplitude_slew_antiwindup_and_unwind();
    test_committed_quantization_and_nearzero_reversal();
    test_exact_reference_boundaries_extreme_positions_and_commit_baseline();
    test_quantized_slew_cumulative_rate_and_sub_lsb_progress();
    printf("yaw_host_speed: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}

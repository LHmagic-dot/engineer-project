#include "x_step_tracker.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(expr) do { ++checks; if (!(expr)) { ++failures; \
    printf("FAIL %s:%d: %s\n", __func__, __LINE__, #expr); } } while (0)
#define NEAR(a,b) CHECK(fabs((double)(a) - (double)(b)) < 0.0001)

static XT_Sample sample_at(int64_t counts, int16_t speed, uint32_t now) {
    XT_Sample sample = {true, true, counts < 0,
        (uint32_t)(counts < 0 ? -counts : counts), now, now, speed};
    return sample;
}

static void test_reset_and_stop(void) {
    XT_State state = {true, -100, 22.0, -3.0f, 42, 999};
    XT_Sample sample = {0};
    int16_t output = 99;
    XT_Reset(&state);
    CHECK(!state.active); CHECK(state.origin_counts == 0);
    NEAR(state.reference_deg, 0); NEAR(state.error_deg, 0);
    CHECK(state.previous_rpm10 == 0); CHECK(state.last_ms == 0);
    state = (XT_State){true, -100, 22.0, -3.0f, 42, 999};
    CHECK(XT_Update(&state, &sample, 1, 0, 100, 1000, &output) == XT_OK);
    CHECK(output == 0); CHECK(!state.active);
    CHECK(state.origin_counts == 0); NEAR(state.reference_deg, 0);
    NEAR(state.error_deg, 0); CHECK(state.previous_rpm10 == 0);
    CHECK(state.last_ms == 0);
}

static void test_initial_feedback_gating(void) {
    for (unsigned scenario = 0; scenario < 8; ++scenario) {
        XT_State state = {0};
        XT_Sample sample = sample_at(900, 0, 1000);
        int16_t output = 99;
        switch (scenario) {
        case 0: sample.position_valid = false; break;
        case 1: sample.speed_valid = false; break;
        case 2: sample.position_at = 700; break;
        case 3: sample.speed_at = 700; break;
        case 4: sample.position_at = 1001; break;
        case 5: sample.speed_at = 1001; break;
        case 6: sample.position_at = 1000u + 0x80000000u; break;
        default: sample.speed_at = 1000u + 0x80000000u; break;
        }
        CHECK(XT_Update(&state, &sample, 1, 20, 100, 1000, &output) == XT_WAIT_FEEDBACK);
        CHECK(output == 0); CHECK(!state.active);
    }
}

static void test_activation_and_coordinate_signs(void) {
    for (int direction = -1; direction <= 1; direction += 2) {
        for (int command = -20; command <= 20; command += 40) {
            XT_State state = {0};
            XT_Sample sample = sample_at(-1000, 0, 1000);
            int16_t output = 0;
            CHECK(XT_Update(&state, &sample, direction, (int16_t)command, 100, 1000, &output) == XT_OK);
            CHECK(state.active); CHECK(state.origin_counts == -1000);
            CHECK(output == command); CHECK(state.previous_rpm10 == command);
            sample = sample_at(-1000 + direction * (command > 0 ? 12 : -12), 0, 1100);
            CHECK(XT_Update(&state, &sample, direction, (int16_t)command, 100, 1100, &output) == XT_OK);
            NEAR(state.reference_deg, command * .06); NEAR(state.error_deg, 0);
            CHECK(output == command);
        }
    }
}

static void test_integrates_previous_request_not_correction(void) {
    XT_State state = {0};
    XT_Sample sample = sample_at(0, 0, 1000);
    int16_t output;
    CHECK(XT_Update(&state, &sample, 1, 20, 100, 1000, &output) == XT_OK);
    sample = sample_at(0, 0, 1100);
    CHECK(XT_Update(&state, &sample, 1, 40, 100, 1100, &output) == XT_OK);
    NEAR(state.reference_deg, 1.2); CHECK(output == 42);
    sample = sample_at(0, 0, 1200);
    CHECK(XT_Update(&state, &sample, 1, 40, 100, 1200, &output) == XT_OK);
    NEAR(state.reference_deg, 3.6); CHECK(output == 47);
}

static void test_prediction_requires_ordered_fresh_speed(void) {
    for (unsigned scenario = 0; scenario < 3; ++scenario) {
        XT_State state = {0};
        XT_Sample sample = sample_at(0, 0, 1000);
        int16_t output;
        CHECK(XT_Update(&state, &sample, 1, 20, 100, 1000, &output) == XT_OK);
        sample = sample_at(0, 20, 1100);
        sample.position_at = 1000;
        sample.speed_at = scenario == 0 ? 999 : (scenario == 1 ? 1000 : 1050);
        CHECK(XT_Update(&state, &sample, 1, 20, 100, 1100, &output) == XT_OK);
        NEAR(state.error_deg, scenario == 0 ? 1.2 : 0.0);
        CHECK(output == (scenario == 0 ? 22 : 20));
    }
}

static void test_active_feedback_failure_preserves_diagnostics(void) {
    for (unsigned scenario = 0; scenario < 6; ++scenario) {
        XT_State state = {true, 100, 2.0, .25f, 20, 1000};
        XT_Sample sample = sample_at(120, 0, 1100);
        int16_t output = 99;
        switch (scenario) {
        case 0: sample.position_valid = false; break;
        case 1: sample.speed_valid = false; break;
        case 2: sample.position_at = 800; break;
        case 3: sample.speed_at = 800; break;
        case 4: sample.position_at = 1101; break;
        default: sample.speed_at = 1101; break;
        }
        CHECK(XT_Update(&state, &sample, 1, 20, 100, 1100, &output) == XT_STALE);
        CHECK(output == 0); CHECK(!state.active);
        CHECK(state.origin_counts == 100); NEAR(state.reference_deg, 2.0);
        CHECK(state.last_ms == 1000); NEAR(state.error_deg, .25);
    }
}

static void test_active_bad_time(void) {
    const uint32_t times[] = {1300, 999};
    for (unsigned i = 0; i < sizeof times / sizeof times[0]; ++i) {
        XT_State state = {true, 100, 2.0, .25f, 20, 1000};
        XT_Sample sample = sample_at(120, 0, times[i]);
        int16_t output = 99;
        CHECK(XT_Update(&state, &sample, 1, 20, 100, times[i], &output) == XT_BAD_TIME);
        CHECK(output == 0); CHECK(!state.active);
        NEAR(state.reference_deg, 2.0); CHECK(state.last_ms == 1000);
    }
}

static void test_time_wrap_and_age_boundary(void) {
    XT_State state = {0};
    XT_Sample sample = sample_at(0, 0, UINT32_MAX - 49u);
    int16_t output;
    CHECK(XT_Update(&state, &sample, 1, 20, 100, UINT32_MAX - 49u, &output) == XT_OK);
    sample = sample_at(12, 0, 50);
    CHECK(XT_Update(&state, &sample, 1, 20, 100, 50, &output) == XT_OK);
    NEAR(state.reference_deg, 1.2); NEAR(state.error_deg, 0);
    XT_Reset(&state);
    sample = sample_at(100, 0, UINT32_MAX - 198u);
    CHECK(XT_Update(&state, &sample, 1, 20, 100, 100, &output) == XT_OK);
    CHECK(output == 20);
}

static void test_deadband_and_correction_limits(void) {
    const double errors[] = {.14, -.14, .15, -.15, .35, -.35, .45, -.45, 4.0, -4.0};
    const int corrections[] = {0, 0, 0, 0, 0, 0, 1, -1, 7, -7};
    for (unsigned i = 0; i < sizeof errors / sizeof errors[0]; ++i) {
        XT_State state = {true, 0, errors[i], 0, 0, 1000};
        XT_Sample sample = sample_at(0, 0, 1000);
        int16_t output;
        CHECK(XT_Update(&state, &sample, 1, 20, 100, 1000, &output) == XT_OK);
        NEAR(state.error_deg, errors[i]); CHECK(output == 20 + corrections[i]);
    }
}

static void test_sign_and_configured_limit(void) {
    const int16_t commands[] = {1, -1, 99, -99};
    const double errors[] = {-5, 5, 5, -5};
    const int expected[] = {1, -1, 100, -100};
    for (unsigned i = 0; i < 4; ++i) {
        XT_State state = {true, 0, errors[i], 0, 0, 1000};
        XT_Sample sample = sample_at(0, 0, 1000);
        int16_t output;
        CHECK(XT_Update(&state, &sample, 1, commands[i], 100, 1000, &output) == XT_OK);
        CHECK(output == expected[i]);
    }
}

static void test_tracking_fault_threshold(void) {
    const double errors[] = {6, -6, 6.001, -6.001};
    for (unsigned i = 0; i < 4; ++i) {
        XT_State state = {true, 100, errors[i], 0, 20, 1000};
        XT_Sample sample = sample_at(100, 0, 1000);
        int16_t output = 99;
        const XT_Result result = XT_Update(&state, &sample, 1, 20, 100, 1000, &output);
        CHECK(result == (i < 2 ? XT_OK : XT_TRACKING_ERROR));
        NEAR(state.error_deg, errors[i]);
        if (i >= 2) { CHECK(output == 0); CHECK(!state.active); }
    }
}

static void test_large_signed_coordinate_difference(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        XT_State state = {0};
        XT_Sample sample = sample_at((int64_t)sign * 4294967000LL, 0, 1000);
        int16_t output;
        CHECK(XT_Update(&state, &sample, sign, 20, 100, 1000, &output) == XT_OK);
        sample = sample_at((int64_t)sign * 4294967012LL, 0, 1100);
        CHECK(XT_Update(&state, &sample, sign, 20, 100, 1100, &output) == XT_OK);
        NEAR(state.error_deg, 0); CHECK(output == 20);
    }
    XT_State state = {0};
    XT_Sample sample = sample_at(-6, 0, 1000);
    int16_t output;
    CHECK(XT_Update(&state, &sample, 1, 20, 100, 1000, &output) == XT_OK);
    sample = sample_at(6, 0, 1100);
    CHECK(XT_Update(&state, &sample, 1, 20, 100, 1100, &output) == XT_OK);
    NEAR(state.error_deg, 0);
}

static void test_long_jog_rebases_in_both_directions(void) {
    for (int direction = -1; direction <= 1; direction += 2) {
        for (int sign = -1; sign <= 1; sign += 2) {
            XT_State state = {0};
            XT_Sample sample = sample_at(12345, 0, 1000);
            int16_t output;
            CHECK(XT_Update(&state, &sample, direction, (int16_t)(100 * sign), 100, 1000, &output) == XT_OK);
            for (unsigned i = 1; i <= 1000; ++i) {
                sample = sample_at(12345 + (int64_t)direction * sign * 60 * i, 0, 1000 + i * 100);
                CHECK(XT_Update(&state, &sample, direction, (int16_t)(100 * sign), 100, 1000 + i * 100, &output) == XT_OK);
                NEAR(state.error_deg, 0); CHECK(output == 100 * sign);
                CHECK(fabs(state.reference_deg) <= 360.0);
                NEAR(state.reference_deg + (double)(state.origin_counts - 12345) * .1 * direction, (double)sign * 6 * i);
            }
        }
    }
}

static void test_quantized_low_speed_positions(void) {
    XT_State state = {0};
    XT_Sample sample = sample_at(0, 0, 1000);
    int16_t output;
    CHECK(XT_Update(&state, &sample, 1, 1, 100, 1000, &output) == XT_OK);
    for (unsigned i = 1; i <= 1000; ++i) {
        /* 0.006 degree requested per tick, observed in 0.1 degree steps. */
        sample = sample_at((int64_t)lround(i * .06), 0, 1000 + i * 10);
        CHECK(XT_Update(&state, &sample, 1, 1, 100, 1000 + i * 10, &output) == XT_OK);
        CHECK(fabsf(state.error_deg) <= .05001f); CHECK(output == 1);
    }
}

static void test_prediction_sign_wrap_and_rebase(void) {
    for (int direction = -1; direction <= 1; direction += 2) {
        for (int sign = -1; sign <= 1; sign += 2) {
            XT_State state = {true, 0, sign * 360.9, 0, 0, 1000};
            XT_Sample sample = sample_at((int64_t)direction * sign * 3600,
                                        (int16_t)(direction * sign * 10), 1000);
            sample.position_at = 950;
            int16_t output;
            CHECK(XT_Update(&state, &sample, direction, (int16_t)(sign * 20), 100, 1000, &output) == XT_OK);
            NEAR(state.error_deg, sign * .6); NEAR(state.reference_deg, sign * .9);
            CHECK(state.origin_counts == (int64_t)direction * sign * 3600);
            sample.speed_at = 1010;
            CHECK(XT_Update(&state, &sample, direction, (int16_t)(sign * 20), 100, 1010, &output) == XT_OK);
            NEAR(state.error_deg, sign * .66); CHECK(output == sign * 21);
        }
    }
    XT_State state = {0};
    XT_Sample sample = sample_at(0, 0, UINT32_MAX - 49u);
    int16_t output;
    CHECK(XT_Update(&state, &sample, 1, 20, 100, UINT32_MAX - 49u, &output) == XT_OK);
    sample.speed_rpm10 = 20; sample.speed_at = 50;
    CHECK(XT_Update(&state, &sample, 1, 20, 100, 50, &output) == XT_OK);
    NEAR(state.error_deg, 0); CHECK(output == 20);
}

int main(void) {
    test_reset_and_stop();
    test_initial_feedback_gating();
    test_activation_and_coordinate_signs();
    test_integrates_previous_request_not_correction();
    test_prediction_requires_ordered_fresh_speed();
    test_active_feedback_failure_preserves_diagnostics();
    test_active_bad_time();
    test_time_wrap_and_age_boundary();
    test_deadband_and_correction_limits();
    test_sign_and_configured_limit();
    test_tracking_fault_threshold();
    test_large_signed_coordinate_difference();
    test_long_jog_rebases_in_both_directions();
    test_quantized_low_speed_positions();
    test_prediction_sign_wrap_and_rebase();
    printf("x_step_tracker: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}

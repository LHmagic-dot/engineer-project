#include "x_step_observer.h"

#include <limits.h>
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(expr) do { ++checks; if (!(expr)) { ++failures; \
    printf("FAIL %s:%d: %s\n", __func__, __LINE__, #expr); } } while (0)

static void update_signed(XO_State *state, int64_t position, uint32_t at) {
    XO_Update(state, (uint32_t)(position < 0 ? -position : position), position < 0, at);
}

static void test_reset(void) {
    XO_State state;
    memset(&state, 0xff, sizeof state);
    XO_Reset(&state);
    CHECK(state.count == 0); CHECK(state.next == 0);
    CHECK(!state.valid); CHECK(state.rpm10 == 0);
    for (unsigned i = 0; i < 12; ++i) {
        CHECK(state.at[i] == 0); CHECK(state.position[i] == 0);
    }
}

static void test_stationary_and_window_boundaries(void) {
    const uint32_t ages[] = {249, 250, 450, 451};
    for (unsigned i = 0; i < sizeof ages / sizeof ages[0]; ++i) {
        XO_State state = {0};
        XO_Update(&state, 1234, false, 1000);
        CHECK(state.count == 1); CHECK(!state.valid); CHECK(state.rpm10 == 0);
        XO_Update(&state, 1234, false, 1000 + ages[i]);
        CHECK(state.count == 2); CHECK(state.rpm10 == 0);
        CHECK(state.valid == (ages[i] >= 250 && ages[i] <= 450));
    }
}

static void test_low_speed_quantization_and_ring(void) {
    for (int direction = -1; direction <= 1; direction += 2) {
        XO_State state = {0};
        for (unsigned i = 0; i < 100; ++i) {
            /* 1.5 RPM -> .9 count/10ms; quantized to 0.1 degree counts. */
            const int64_t counts = (int64_t)((i * 63u + 5u) / 10u);
            update_signed(&state, direction * counts, 1000 + i * 70);
            CHECK(state.count == (i < 12 ? i + 1 : 12));
            CHECK(state.next < 12);
            CHECK(state.valid == (i >= 4));
            if (state.valid) CHECK(state.rpm10 == direction * 15);
        }
    }
}

static void test_intermittent_full_step_jumps(void) {
    for (int direction = -1; direction <= 1; direction += 2) {
        XO_State state = {0};
        for (unsigned i = 0; i <= 8; ++i) {
            /* Native position arrives as 1.8 degree steps every 200ms.
             * A 300ms measurement window reports 1.0 or 2.0 RPM. */
            update_signed(&state, direction * (int64_t)(i / 2u) * 18, 1000 + i * 100);
            if (i >= 3) {
                CHECK(state.valid);
                CHECK(state.rpm10 == direction * (i % 2u ? 10 : 20));
                CHECK(state.rpm10 * direction < 100);
            }
        }
    }
}

static void test_actual_ten_rpm_and_signed_crossing(void) {
    for (int direction = -1; direction <= 1; direction += 2) {
        XO_State state = {0};
        update_signed(&state, -direction * 90, 1000);
        update_signed(&state, direction * 90, 1300);
        CHECK(state.valid); CHECK(state.rpm10 == direction * 100);
    }
}

static void test_nearest_eligible_window(void) {
    XO_State state = {0};
    XO_Update(&state, 0, false, 1000);
    XO_Update(&state, 6, false, 1050);
    XO_Update(&state, 18, false, 1100);
    XO_Update(&state, 24, false, 1350);
    CHECK(state.valid); CHECK(state.rpm10 == 4); /* (24-18)*1000/(6*250). */
}

static void test_time_wrap(void) {
    XO_State state = {0};
    XO_Update(&state, 100, false, UINT32_MAX - 99u);
    XO_Update(&state, 127, false, 200);
    CHECK(state.count == 2); CHECK(state.valid); CHECK(state.rpm10 == 15);
}

static void test_duplicate_timestamp_is_ignored(void) {
    XO_State state = {0};
    XO_Update(&state, 0, false, 1000);
    XO_Update(&state, UINT32_MAX, true, 1000);
    CHECK(state.count == 1); CHECK(state.next == 1);
    CHECK(state.position[0] == 0); CHECK(!state.valid);
    XO_Update(&state, 27, false, 1300);
    CHECK(state.valid); CHECK(state.rpm10 == 15);
    XO_Update(&state, 999, false, 1300);
    CHECK(state.count == 2); CHECK(state.next == 2);
    CHECK(state.position[1] == 27); CHECK(state.valid); CHECK(state.rpm10 == 15);
}

static void test_gap_and_backwards_reset(void) {
    const uint32_t next_at[] = {1800, 1801, 1299};
    for (unsigned i = 0; i < sizeof next_at / sizeof next_at[0]; ++i) {
        XO_State state = {0};
        XO_Update(&state, 0, false, 1000);
        XO_Update(&state, 27, false, 1300);
        XO_Update(&state, 9999, true, next_at[i]);
        CHECK(state.count == 1); CHECK(state.next == 1);
        CHECK(!state.valid); CHECK(state.rpm10 == 0);
        CHECK(state.at[0] == next_at[i]); CHECK(state.position[0] == -9999);
        XO_Update(&state, 9972, true, next_at[i] + 300u);
        CHECK(state.valid); CHECK(state.rpm10 == 15);
    }
}

static void test_insufficient_window_clears_previous_result(void) {
    XO_State state = {0};
    XO_Update(&state, 0, false, 1000);
    XO_Update(&state, 27, false, 1300);
    CHECK(state.valid); CHECK(state.rpm10 == 15);
    XO_Update(&state, 70, false, 1799);
    CHECK(!state.valid); CHECK(state.rpm10 == 0);
    CHECK(state.count == 3);
}

static void test_saturation_and_signed_rounding(void) {
    for (int direction = -1; direction <= 1; direction += 2) {
        XO_State state = {0};
        update_signed(&state, -(int64_t)direction * UINT32_MAX, 1000);
        update_signed(&state, (int64_t)direction * UINT32_MAX, 1250);
        CHECK(state.valid); CHECK(state.rpm10 == direction * 30000);
        XO_Reset(&state);
        XO_Update(&state, 0, false, 1000);
        update_signed(&state, direction * 3, 1250);
        CHECK(state.valid); CHECK(state.rpm10 == direction * 2);
        XO_Reset(&state);
        XO_Update(&state, 0, false, 1000);
        update_signed(&state, direction * 3, 1400); /* Exactly +/-1.25. */
        CHECK(state.valid); CHECK(state.rpm10 == direction);
        XO_Reset(&state);
        XO_Update(&state, 0, false, 1000);
        update_signed(&state, direction * 6, 1400); /* +/-2.5 rounds away from zero. */
        CHECK(state.valid); CHECK(state.rpm10 == direction * 3);
        XO_Reset(&state);
        XO_Update(&state, 0, false, 1000);
        update_signed(&state, direction * 9, 1300); /* Exactly +/-5. */
        CHECK(state.valid); CHECK(state.rpm10 == direction * 5);
        XO_Reset(&state);
        XO_Update(&state, 0, false, 1000);
        update_signed(&state, direction * 9, 1250); /* Exactly +/-6. */
        CHECK(state.valid); CHECK(state.rpm10 == direction * 6);
    }
}

int main(void) {
    test_reset();
    test_stationary_and_window_boundaries();
    test_low_speed_quantization_and_ring();
    test_intermittent_full_step_jumps();
    test_actual_ten_rpm_and_signed_crossing();
    test_nearest_eligible_window();
    test_time_wrap();
    test_duplicate_timestamp_is_ignored();
    test_gap_and_backwards_reset();
    test_insufficient_window_clears_previous_result();
    test_saturation_and_signed_rounding();
    printf("x_step_observer: %u checks, %u failures\n", checks, failures);
    return failures ? 1 : 0;
}

/*
 * robot_test.c - Portable pure-C unit tests for dialtone-robot kinematic limits,
 * motion-slewing safety bounds, and 1 kHz debounced torque ceiling watchdog
 * (runs on macOS, Linux, and Windows via cc/clang/gcc/zig).
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define MAX_AXES 9
#define TORQUE_TRIP_TICKS_DEFAULT 5
#define TORQUE_LIMIT_MIN_PERMILLE 100
#define TORQUE_LIMIT_MAX_PERMILLE 3000

static const double k_gear_ratio[MAX_AXES] = {
    100.0, 100.0, 100.0, 95.45, 100.0, 50.0, 100.0, 100.0, 100.0
};
static const double k_safe_min_rad[MAX_AXES] = {
    -2.80, -1.70, -2.40, -2.90, -2.00, -3.05, -2.50, -2.50, -3.15
};
static const double k_safe_max_rad[MAX_AXES] = {
     2.80,  1.70,  2.40,  2.90,  2.00,  3.05,  2.50,  2.50,  3.15
};
static const double k_max_vel_rad_s[MAX_AXES] = {
    1.3962634, 1.3962634, 1.3962634, 1.3962634, 1.3962634, 1.3962634, 2.2, 2.2, 0.5
};
static const int k_max_torque_permille[MAX_AXES] = {
    1200, 1200, 1200, 1000, 900, 900, 1200, 1200, 1200
};

static double clamp_axis(int axis, double rad) {
    if (rad < k_safe_min_rad[axis]) return k_safe_min_rad[axis];
    if (rad > k_safe_max_rad[axis]) return k_safe_max_rad[axis];
    return rad;
}

static double slew_step(int axis, double cur, double target, double dt_s) {
    double clamped = clamp_axis(axis, target);
    double max_step = k_max_vel_rad_s[axis] * dt_s;
    double delta = clamped - cur;
    if (delta > max_step) return cur + max_step;
    if (delta < -max_step) return cur - max_step;
    return clamped;
}

static bool torque_watchdog_step(
    int axis,
    int16_t actual_torque,
    int max_torque_permille,
    int trip_ticks,
    int *over_ticks,
    unsigned int *fault_mask,
    int *trip_axis,
    int *trip_permille)
{
    if (trip_ticks < 1) trip_ticks = 1;
    if (max_torque_permille < TORQUE_LIMIT_MIN_PERMILLE) max_torque_permille = TORQUE_LIMIT_MIN_PERMILLE;
    if (max_torque_permille > TORQUE_LIMIT_MAX_PERMILLE) max_torque_permille = TORQUE_LIMIT_MAX_PERMILLE;
    int trq = (int)actual_torque;
    int abs_trq = (trq < 0) ? -trq : trq;
    if (abs_trq > max_torque_permille) {
        (*over_ticks)++;
        if (*over_ticks >= trip_ticks) {
            bool newly_tripped = ((*fault_mask & (1U << axis)) == 0);
            *fault_mask |= (1U << axis);
            if (*trip_axis == 0) {
                *trip_axis = axis + 1;
                *trip_permille = trq;
            }
            return newly_tripped;
        }
    } else {
        *over_ticks = 0;
    }
    return false;
}

static int test_torque_watchdog(void) {
    /* 1. 4-tick +1507 permille EMI glitch on J2 (axis=1, limit=1200) followed by normal reading must NOT trip */
    int over_ticks = 0;
    unsigned int fault_mask = 0;
    int trip_axis = 0, trip_permille = 0;
    for (int t = 0; t < 4; t++) {
        if (torque_watchdog_step(1, 1507, k_max_torque_permille[1], TORQUE_TRIP_TICKS_DEFAULT,
                                 &over_ticks, &fault_mask, &trip_axis, &trip_permille)) {
            fprintf(stderr, "torque watchdog tripped prematurely on tick %d\n", t + 1);
            return 1;
        }
    }
    if (fault_mask != 0 || trip_axis != 0 || over_ticks != 4) {
        fprintf(stderr, "4-tick glitch unexpectedly tripped: mask=%u axis=%d ticks=%d\n", fault_mask, trip_axis, over_ticks);
        return 1;
    }
    /* Single normal tick resets debounce counter */
    torque_watchdog_step(1, 320, k_max_torque_permille[1], TORQUE_TRIP_TICKS_DEFAULT,
                         &over_ticks, &fault_mask, &trip_axis, &trip_permille);
    if (over_ticks != 0 || fault_mask != 0) {
        fprintf(stderr, "normal tick did not reset debounce counter\n");
        return 1;
    }

    /* 2. 5 consecutive ticks of +1507 permille on J2 MUST trip and latch on tick 5 */
    bool tripped_on_5 = false;
    for (int t = 0; t < 5; t++) {
        bool fired = torque_watchdog_step(1, 1507, k_max_torque_permille[1], TORQUE_TRIP_TICKS_DEFAULT,
                                          &over_ticks, &fault_mask, &trip_axis, &trip_permille);
        if (t < 4 && fired) {
            fprintf(stderr, "tripped too early on tick %d\n", t + 1);
            return 1;
        }
        if (t == 4) tripped_on_5 = fired;
    }
    if (!tripped_on_5 || fault_mask != (1U << 1) || trip_axis != 2 || trip_permille != 1507) {
        fprintf(stderr, "5-tick +1507 permille failed to trip/latch: fired=%d mask=%u axis=%d trq=%d\n",
                tripped_on_5, fault_mask, trip_axis, trip_permille);
        return 1;
    }
    /* Subsequent normal reading must NOT clear the latch (explicit clear_faults/disable required) */
    torque_watchdog_step(1, 100, k_max_torque_permille[1], TORQUE_TRIP_TICKS_DEFAULT,
                         &over_ticks, &fault_mask, &trip_axis, &trip_permille);
    if (fault_mask != (1U << 1) || trip_axis != 2 || trip_permille != 1507) {
        fprintf(stderr, "torque fault latch did not stay latched after torque dropped\n");
        return 1;
    }

    /* 3. Negative torque (-1100 permille on J5, limit=900) also trips after 5 ticks */
    over_ticks = 0; fault_mask = 0; trip_axis = 0; trip_permille = 0;
    for (int t = 0; t < 5; t++) {
        torque_watchdog_step(4, -1100, k_max_torque_permille[4], TORQUE_TRIP_TICKS_DEFAULT,
                             &over_ticks, &fault_mask, &trip_axis, &trip_permille);
    }
    if (fault_mask != (1U << 4) || trip_axis != 5 || trip_permille != -1100) {
        fprintf(stderr, "negative torque -1100 on J5 failed to trip: mask=%u axis=%d trq=%d\n",
                fault_mask, trip_axis, trip_permille);
        return 1;
    }
    return 0;
}

int main(void) {
    for (int i = 0; i < MAX_AXES; i++) {
        if (k_gear_ratio[i] <= 0.0 || k_safe_min_rad[i] >= k_safe_max_rad[i] || k_max_vel_rad_s[i] <= 0.0) {
            fprintf(stderr, "invalid kinematic table on axis %d\n", i);
            return 1;
        }
        double hi = clamp_axis(i, 99.0);
        double lo = clamp_axis(i, -99.0);
        if (fabs(hi - k_safe_max_rad[i]) > 1e-9 || fabs(lo - k_safe_min_rad[i]) > 1e-9) {
            fprintf(stderr, "clamp_axis failed on axis %d\n", i);
            return 1;
        }
        double step = slew_step(i, 0.0, 10.0, 0.004); /* 250 Hz tick */
        double expected = k_max_vel_rad_s[i] * 0.004;
        if (fabs(step - expected) > 1e-9) {
            fprintf(stderr, "slew_step failed on axis %d: got=%f want=%f\n", i, step, expected);
            return 1;
        }
    }
    if (test_torque_watchdog() != 0) {
        return 1;
    }
    printf("PASS: robot_test.c (%d axes kinematics, clamping, 250Hz slewing, 1kHz torque watchdog verified)\n", MAX_AXES);
    return 0;
}

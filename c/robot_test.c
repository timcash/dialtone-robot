/*
 * robot_test.c - Portable pure-C unit tests for dialtone-robot kinematic limits
 * and motion-slewing safety bounds (runs on macOS, Linux, and Windows via cc/clang/gcc/zig).
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define MAX_AXES 9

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
    printf("PASS: robot_test.c (%d axes kinematics, clamping, 250Hz slewing verified)\n", MAX_AXES);
    return 0;
}

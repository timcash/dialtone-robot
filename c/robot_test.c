/*
 * robot_test.c - Portable pure-C unit tests for dialtone-robot kinematic limits,
 * motion-slewing safety bounds, 1 kHz debounced torque ceiling watchdog, and
 * Hazard #8 zero-motion-on-reenable safety invariants
 * (runs on macOS, Linux, and Windows via cc/clang/gcc/zig).
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_AXES 9
#define MOTOR_CPR 131072.0
#define TWO_PI 6.28318530717958647692
#define TORQUE_TRIP_TICKS_DEFAULT 5
#define TORQUE_LIMIT_MIN_PERMILLE 100
#define TORQUE_LIMIT_MAX_PERMILLE 3000

static const double k_gear_ratio[MAX_AXES] = {
    100.0, 100.0, 100.0, 95.45, 100.0, 50.0, 100.0, 100.0, 100.0
};
static const double k_sign[MAX_AXES] = {
    -1.0, -1.0, -1.0, 1.0, -1.0, -1.0, 1.0, 1.0, 1.0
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
static const double k_max_acc_rad_s2[MAX_AXES] = {
    12.5663706, 12.5663706, 12.5663706, 2.3697713, 12.5663706, 12.5663706, 3.0, 3.0, 1.5
};
static const int k_max_torque_permille[MAX_AXES] = {
    1200, 1200, 1200, 1000, 900, 900, 1200, 1200, 1200
};

static inline double rad_to_counts(int ax, double rad) {
    return k_sign[ax] * rad * ((MOTOR_CPR * k_gear_ratio[ax]) / TWO_PI);
}

static inline double counts_to_rad(int ax, double counts) {
    return k_sign[ax] * (counts / ((MOTOR_CPR * k_gear_ratio[ax]) / TWO_PI));
}

static double clamp_axis(int axis, double rad) {
    if (rad < k_safe_min_rad[axis]) return k_safe_min_rad[axis];
    if (rad > k_safe_max_rad[axis]) return k_safe_max_rad[axis];
    return rad;
}

static double clamp_goal_inward_rad(int axis, double cur_rad, double req_rad) {
    double lo = k_safe_min_rad[axis];
    double hi = k_safe_max_rad[axis];
    if (cur_rad < lo) {
        lo = cur_rad;
    } else if (cur_rad > hi) {
        hi = cur_rad;
    }
    if (req_rad < lo) return lo;
    if (req_rad > hi) return hi;
    return req_rad;
}

static double slew_step(int axis, double cur, double target, double dt_s) {
    double clamped = clamp_axis(axis, target);
    double max_step = k_max_vel_rad_s[axis] * dt_s;
    double delta = clamped - cur;
    if (delta > max_step) return cur + max_step;
    if (delta < -max_step) return cur - max_step;
    return clamped;
}

typedef struct {
    int32_t actual_pos;
    double  cmd_pos;
    double  cmd_vel;
    double  goal_pos;
    double  hold_at_enable_pos;
    int     fault_reset_ticks;
    bool    op_latched;
} test_axis_rt_t;

typedef struct {
    bool         enable_req;
    bool         estop_active;
    bool         all_op_enabled;
    bool         fault_reset_req;
    bool         clear_drive_faults_req;
    bool         hm35_req;
    int          fault_count;
    unsigned int torque_fault_mask;
    unsigned int drive_fault_mask;
    double       hold_at_enable[MAX_AXES];
    double       goal_rad[MAX_AXES];
    bool         goal_valid[MAX_AXES];
    test_axis_rt_t snap[MAX_AXES];
} test_shared_t;

static void slew_axis_counts(test_axis_rt_t *st, double target_cnt, double max_vel_cps, double max_acc_cps2, double dt) {
    double err = target_cnt - st->cmd_pos;
    if (fabs(err) < 0.5 && fabs(st->cmd_vel) < max_acc_cps2 * dt) {
        st->cmd_pos = target_cnt;
        st->cmd_vel = 0.0;
        return;
    }
    double v_stop = sqrt(2.0 * max_acc_cps2 * fabs(err));
    double v_des = fmin(max_vel_cps, v_stop);
    if (err < 0.0) v_des = -v_des;

    double dv_max = max_acc_cps2 * dt;
    double dv = v_des - st->cmd_vel;
    if (dv >  dv_max) dv =  dv_max;
    if (dv < -dv_max) dv = -dv_max;
    st->cmd_vel += dv;

    double next_pos = st->cmd_pos + st->cmd_vel * dt;
    if ((err > 0.0 && next_pos > target_cnt) || (err < 0.0 && next_pos < target_cnt)) {
        st->cmd_pos = target_cnt;
        st->cmd_vel = 0.0;
    } else {
        st->cmd_pos = next_pos;
    }
}

static uint16_t fault_controlword_step(
    int ax,
    bool enable_req,
    int *fault_reset_ticks,
    unsigned int *drive_fault_mask,
    bool *newly_latched)
{
    if (newly_latched) *newly_latched = false;
    if (enable_req) {
        *fault_reset_ticks = 0;
        if ((*drive_fault_mask & (1U << ax)) == 0) {
            *drive_fault_mask |= (1U << ax);
            if (newly_latched) *newly_latched = true;
        }
        return 0x0000;
    }
    if (*fault_reset_ticks > 0) {
        uint16_t cw = (*fault_reset_ticks > 20) ? 0x0080 : 0x0000;
        (*fault_reset_ticks)--;
        return cw;
    }
    return 0x0000;
}

static bool sim_cmd_reset(test_shared_t *sh) {
    sh->estop_active = false;
    sh->enable_req = false;
    sh->fault_reset_req = true;
    sh->clear_drive_faults_req = true;
    sh->torque_fault_mask = 0;
    sh->drive_fault_mask = 0;
    for (int i = 0; i < MAX_AXES; i++) {
        double act = counts_to_rad(i, (double)sh->snap[i].actual_pos);
        sh->hold_at_enable[i] = act;
        sh->goal_rad[i] = act;
        sh->goal_valid[i] = false;
    }
    return true;
}

static bool sim_cmd_enable(test_shared_t *sh) {
    if (sh->estop_active || sh->torque_fault_mask != 0 ||
        sh->drive_fault_mask != 0 || sh->fault_count > 0) {
        return false;
    }
    for (int i = 0; i < MAX_AXES; i++) {
        double act = counts_to_rad(i, (double)sh->snap[i].actual_pos);
        sh->hold_at_enable[i] = act;
        sh->goal_rad[i] = act;
        sh->goal_valid[i] = false;
    }
    sh->enable_req = true;
    return true;
}

static bool sim_cmd_move(test_shared_t *sh, int control_axes, const double *q, int n) {
    if (sh->estop_active || sh->torque_fault_mask != 0 || sh->drive_fault_mask != 0) {
        return false;
    }
    if (!sh->enable_req || !sh->all_op_enabled) {
        return false;
    }
    int apply_n = (n < control_axes) ? n : control_axes;
    for (int i = 0; i < apply_n; i++) {
        double cur_rad = counts_to_rad(i, sh->snap[i].cmd_pos);
        sh->goal_rad[i] = clamp_goal_inward_rad(i, cur_rad, q[i]);
        sh->goal_valid[i] = true;
    }
    return true;
}

static bool sim_cmd_home_hm35(test_shared_t *sh) {
    if (sh->estop_active || sh->torque_fault_mask != 0 ||
        sh->drive_fault_mask != 0 || sh->fault_count > 0) {
        return false;
    }
    if (!sh->enable_req) {
        return false;
    }
    for (int i = 0; i < MAX_AXES; i++) {
        double act = counts_to_rad(i, (double)sh->snap[i].actual_pos);
        sh->hold_at_enable[i] = act;
        sh->goal_rad[i] = act;
        sh->goal_valid[i] = false;
    }
    sh->hm35_req = true;
    return true;
}

static void sim_op_axis_step(
    int ax,
    int control_axes,
    test_axis_rt_t *st,
    bool req_valid,
    double req_rad,
    double vel_scale,
    double max_vel_cap,
    double dt)
{
    if (!st->op_latched) {
        st->hold_at_enable_pos = (double)st->actual_pos;
        st->cmd_pos = st->hold_at_enable_pos;
        st->goal_pos = st->hold_at_enable_pos;
        st->cmd_vel = 0.0;
        st->op_latched = true;
    }
    if (!req_valid || ax >= control_axes) {
        st->goal_pos = st->hold_at_enable_pos;
        st->cmd_pos = st->hold_at_enable_pos;
        st->cmd_vel = 0.0;
        return;
    }
    double cmd_rad = counts_to_rad(ax, st->cmd_pos);
    if ((cmd_rad < k_safe_min_rad[ax] && req_rad <= cmd_rad) ||
        (cmd_rad > k_safe_max_rad[ax] && req_rad >= cmd_rad)) {
        st->goal_pos = st->cmd_pos;
    } else {
        double safe_rad = clamp_goal_inward_rad(ax, cmd_rad, req_rad);
        st->goal_pos = rad_to_counts(ax, safe_rad);
    }
    double cpr_rad = (MOTOR_CPR * k_gear_ratio[ax]) / TWO_PI;
    double eff_vel = fmin(k_max_vel_rad_s[ax] * vel_scale, max_vel_cap);
    double eff_acc = k_max_acc_rad_s2[ax] * vel_scale;
    slew_axis_counts(st, st->goal_pos, eff_vel * cpr_rad, eff_acc * cpr_rad, dt);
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

static int test_reenable_outside_soft_limits(void) {
    /* J6 (axis=5) rests outside lower soft limit: -3.3128 rad (-189.812 deg) vs -3.05 rad */
    const int j6 = 5;
    const double j6_outside_rad = -3.3128;
    const int32_t j6_actual_cnt = (int32_t)llround(rad_to_counts(j6, j6_outside_rad));
    const double j6_exact_rad = counts_to_rad(j6, (double)j6_actual_cnt);

    /* J5 (axis=4) rests outside upper soft limit: +2.25 rad vs +2.00 rad */
    const int j5 = 4;
    const double j5_outside_rad = 2.25;
    const int32_t j5_actual_cnt = (int32_t)llround(rad_to_counts(j5, j5_outside_rad));
    const double j5_exact_rad = counts_to_rad(j5, (double)j5_actual_cnt);

    test_shared_t sh;
    memset(&sh, 0, sizeof(sh));
    sh.snap[j6].actual_pos = j6_actual_cnt;
    sh.snap[j5].actual_pos = j5_actual_cnt;

    /* 1. reset/clear_faults must NOT clamp actual_pos into soft limits */
    if (!sim_cmd_reset(&sh)) {
        fprintf(stderr, "reset failed\n");
        return 1;
    }
    if (fabs(sh.hold_at_enable[j6] - j6_exact_rad) > 1e-9 ||
        fabs(sh.goal_rad[j6] - j6_exact_rad) > 1e-9 ||
        sh.goal_valid[j6]) {
        fprintf(stderr, "reset clamped J6 or set goal_valid: hold=%.6f goal=%.6f valid=%d\n",
                sh.hold_at_enable[j6], sh.goal_rad[j6], sh.goal_valid[j6]);
        return 1;
    }

    /* 2. enable must latch exact actual_pos with goal_valid = false (no clamping!) */
    if (!sim_cmd_enable(&sh)) {
        fprintf(stderr, "enable failed\n");
        return 1;
    }
    if (!sh.enable_req ||
        fabs(sh.hold_at_enable[j6] - j6_exact_rad) > 1e-9 ||
        fabs(sh.goal_rad[j6] - j6_exact_rad) > 1e-9 ||
        sh.goal_valid[j6] ||
        fabs(sh.hold_at_enable[j5] - j5_exact_rad) > 1e-9 ||
        sh.goal_valid[j5]) {
        fprintf(stderr, "enable violated zero-motion invariant on J6/J5\n");
        return 1;
    }

    /* 3. Run 250 OP cycles (1s at 250 Hz) with no post-OP motion command -> ZERO motion */
    test_axis_rt_t rt[MAX_AXES];
    memset(rt, 0, sizeof(rt));
    rt[j6].actual_pos = j6_actual_cnt;
    rt[j5].actual_pos = j5_actual_cnt;

    for (int tick = 0; tick < 250; tick++) {
        sim_op_axis_step(j6, 6, &rt[j6], sh.goal_valid[j6], sh.goal_rad[j6], 0.20, 0.20, 0.004);
        sim_op_axis_step(j5, 6, &rt[j5], sh.goal_valid[j5], sh.goal_rad[j5], 0.20, 0.20, 0.004);
        if (rt[j6].cmd_pos != (double)j6_actual_cnt ||
            rt[j6].goal_pos != (double)j6_actual_cnt ||
            rt[j6].cmd_vel != 0.0) {
            fprintf(stderr, "J6 moved on OP tick %d without command: cmd=%.3f actual=%d vel=%.6f\n",
                    tick, rt[j6].cmd_pos, j6_actual_cnt, rt[j6].cmd_vel);
            return 1;
        }
        if (rt[j5].cmd_pos != (double)j5_actual_cnt ||
            rt[j5].goal_pos != (double)j5_actual_cnt ||
            rt[j5].cmd_vel != 0.0) {
            fprintf(stderr, "J5 moved on OP tick %d without command: cmd=%.3f actual=%d vel=%.6f\n",
                    tick, rt[j5].cmd_pos, j5_actual_cnt, rt[j5].cmd_vel);
            return 1;
        }
    }

    /* Pre-OP move must be rejected while all_op_enabled is false */
    double pre_op_q[6] = {0.0, 0.0, 0.0, 0.0, 0.0, -3.20};
    if (sim_cmd_move(&sh, 6, pre_op_q, 6)) {
        fprintf(stderr, "pre-OP move was unexpectedly accepted\n");
        return 1;
    }

    /* Publish OP snapshot */
    sh.all_op_enabled = true;
    memcpy(sh.snap, rt, sizeof(rt));

    /* 4. Explicit post-OP outward command while outside soft limits -> ZERO motion (never outward, never auto-clamp to -3.05 / +2.00) */
    double outward_q[6] = {0.0, 0.0, 0.0, 0.0, 2.50, -3.50};
    if (!sim_cmd_move(&sh, 6, outward_q, 6)) {
        fprintf(stderr, "post-OP move rejected unexpectedly\n");
        return 1;
    }
    if (fabs(sh.goal_rad[j6] - j6_exact_rad) > 1e-9 ||
        fabs(sh.goal_rad[j5] - j5_exact_rad) > 1e-9) {
        fprintf(stderr, "outward move did not hold outside-limit axes: j6=%.6f (want %.6f) j5=%.6f (want %.6f)\n",
                sh.goal_rad[j6], j6_exact_rad, sh.goal_rad[j5], j5_exact_rad);
        return 1;
    }
    for (int tick = 0; tick < 50; tick++) {
        sim_op_axis_step(j6, 6, &rt[j6], sh.goal_valid[j6], sh.goal_rad[j6], 0.20, 0.20, 0.004);
        sim_op_axis_step(j5, 6, &rt[j5], sh.goal_valid[j5], sh.goal_rad[j5], 0.20, 0.20, 0.004);
        if (rt[j6].cmd_pos != (double)j6_actual_cnt || rt[j5].cmd_pos != (double)j5_actual_cnt) {
            fprintf(stderr, "outward post-OP command caused motion on tick %d\n", tick);
            return 1;
        }
    }

    /* 5. Explicit post-OP inward command toward safe interval -> allowed smoothly inward */
    memcpy(sh.snap, rt, sizeof(rt));
    double inward_q[6] = {0.0, 0.0, 0.0, 0.0, 2.10, -3.20};
    if (!sim_cmd_move(&sh, 6, inward_q, 6)) {
        fprintf(stderr, "inward post-OP move rejected unexpectedly\n");
        return 1;
    }
    if (fabs(sh.goal_rad[j6] - (-3.20)) > 1e-9 || fabs(sh.goal_rad[j5] - 2.10) > 1e-9) {
        fprintf(stderr, "inward move target incorrect: j6=%.6f j5=%.6f\n", sh.goal_rad[j6], sh.goal_rad[j5]);
        return 1;
    }
    for (int tick = 0; tick < 500; tick++) {
        sim_op_axis_step(j6, 6, &rt[j6], sh.goal_valid[j6], sh.goal_rad[j6], 0.20, 0.20, 0.004);
        sim_op_axis_step(j5, 6, &rt[j5], sh.goal_valid[j5], sh.goal_rad[j5], 0.20, 0.20, 0.004);
    }
    double j6_after = counts_to_rad(j6, rt[j6].cmd_pos);
    double j5_after = counts_to_rad(j5, rt[j5].cmd_pos);
    if (fabs(j6_after - (-3.20)) > 1e-4 || fabs(j5_after - 2.10) > 1e-4) {
        fprintf(stderr, "inward move did not converge: j6=%.6f (want -3.20) j5=%.6f (want 2.10)\n",
                j6_after, j5_after);
        return 1;
    }

    /* 6. After moving partway inward to -3.20 (still below -3.05), outward -3.25 must still be blocked */
    double blocked_back = clamp_goal_inward_rad(j6, j6_after, -3.25);
    if (fabs(blocked_back - j6_after) > 1e-9) {
        fprintf(stderr, "outward move from -3.20 to -3.25 was not blocked: got=%.6f\n", blocked_back);
        return 1;
    }
    /* Opposite-side overshoot from outside lower limit clamps to +3.05 */
    double clamped_hi = clamp_goal_inward_rad(j6, j6_after, 9.0);
    if (fabs(clamped_hi - k_safe_max_rad[j6]) > 1e-9) {
        fprintf(stderr, "opposite-side overshoot did not clamp to safe_max: got=%.6f\n", clamped_hi);
        return 1;
    }
    return 0;
}

static int test_drive_fault_no_auto_retry(void) {
    /* Verify a drive fault while enable_req == true NEVER emits 0x0080 and latches off cleanly. */
    const int fault_ax = 2; /* J3 */
    int fault_reset_ticks = 40; /* even stale reset ticks must be zeroed while enabled */
    unsigned int drive_fault_mask = 0;
    bool newly_latched = false;

    for (int cycle = 0; cycle < 320; cycle++) {
        uint16_t cw = fault_controlword_step(
            fault_ax, true, &fault_reset_ticks, &drive_fault_mask, &newly_latched);
        if (cw == 0x0080 || cw != 0x0000) {
            fprintf(stderr, "drive fault while enabled emitted cw=0x%04x on cycle %d (must be 0x0000)\n",
                    (unsigned int)cw, cycle);
            return 1;
        }
        if (cycle == 0 && !newly_latched) {
            fprintf(stderr, "drive fault did not report newly_latched on first fault cycle\n");
            return 1;
        }
        if (cycle > 0 && newly_latched) {
            fprintf(stderr, "drive fault reported newly_latched again on cycle %d\n", cycle);
            return 1;
        }
        if (drive_fault_mask != (1U << fault_ax) || fault_reset_ticks != 0) {
            fprintf(stderr, "drive fault latch/ticks invalid on cycle %d: mask=%u ticks=%d\n",
                    cycle, drive_fault_mask, fault_reset_ticks);
            return 1;
        }
    }

    /* Once latched off, enable must be rejected until explicitly cleared via reset/clear_faults */
    test_shared_t sh;
    memset(&sh, 0, sizeof(sh));
    sh.drive_fault_mask = drive_fault_mask;
    sh.fault_count = 1;
    if (sim_cmd_enable(&sh)) {
        fprintf(stderr, "enable succeeded while drive_fault_mask was latched\n");
        return 1;
    }
    if (sh.enable_req) {
        fprintf(stderr, "enable_req became true despite drive_fault_mask\n");
        return 1;
    }

    /* Explicit reset/clear_faults while disabled clears latch and pulses bounded 0x0080 (20 high, 20 low, then 0) */
    if (!sim_cmd_reset(&sh) || sh.enable_req || sh.drive_fault_mask != 0) {
        fprintf(stderr, "reset did not cleanly clear drive fault latch while disabled\n");
        return 1;
    }
    fault_reset_ticks = 40;
    drive_fault_mask = 0;
    int high_ticks = 0;
    for (int cycle = 0; cycle < 160; cycle++) {
        uint16_t cw = fault_controlword_step(
            fault_ax, false, &fault_reset_ticks, &drive_fault_mask, &newly_latched);
        if (cycle < 20) {
            if (cw != 0x0080) {
                fprintf(stderr, "explicit clear_faults expected 0x0080 on tick %d, got 0x%04x\n", cycle, cw);
                return 1;
            }
            high_ticks++;
        } else {
            if (cw != 0x0000) {
                fprintf(stderr, "explicit clear_faults emitted unexpected cw=0x%04x on tick %d\n", cw, cycle);
                return 1;
            }
        }
    }
    if (high_ticks != 20 || drive_fault_mask != 0) {
        fprintf(stderr, "explicit clear_faults pulse count wrong: high_ticks=%d mask=%u\n",
                high_ticks, drive_fault_mask);
        return 1;
    }
    return 0;
}

static int test_home_hm35_no_auto_enable(void) {
    test_shared_t sh;
    memset(&sh, 0, sizeof(sh));
    sh.enable_req = false;
    sh.hm35_req = false;
    sh.snap[5].actual_pos = (int32_t)llround(rad_to_counts(5, -3.3128));

    /* Calling home_hm35 while drives are disabled must fail and NEVER auto-enable drives */
    if (sim_cmd_home_hm35(&sh)) {
        fprintf(stderr, "home_hm35 unexpectedly succeeded while drives disabled\n");
        return 1;
    }
    if (sh.enable_req || sh.hm35_req) {
        fprintf(stderr, "home_hm35 auto-enabled drives or queued hm35 while disabled: enable=%d hm35=%d\n",
                sh.enable_req, sh.hm35_req);
        return 1;
    }

    /* After explicit enable, home_hm35 is allowed and keeps goal_valid=false without clamping */
    if (!sim_cmd_enable(&sh) || !sh.enable_req) {
        fprintf(stderr, "explicit enable before home_hm35 failed\n");
        return 1;
    }
    if (!sim_cmd_home_hm35(&sh) || !sh.hm35_req || !sh.enable_req) {
        fprintf(stderr, "home_hm35 failed after explicit enable\n");
        return 1;
    }
    for (int i = 0; i < MAX_AXES; i++) {
        if (sh.goal_valid[i]) {
            fprintf(stderr, "home_hm35 left goal_valid[%d] true\n", i);
            return 1;
        }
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
    if (test_reenable_outside_soft_limits() != 0) {
        return 1;
    }
    if (test_drive_fault_no_auto_retry() != 0) {
        return 1;
    }
    if (test_home_hm35_no_auto_enable() != 0) {
        return 1;
    }
    printf("PASS: robot_test.c (%d axes kinematics, clamping, 250Hz slewing, 1kHz torque watchdog, zero-motion reenable, no fault auto-retry, no hm35 auto-enable verified)\n", MAX_AXES);
    return 0;
}

/*
 * robot_revpi.c - Minimal standalone real-time EtherCAT controller for RevPi.
 *
 * Zero legacy daemons, zero Python, zero NATS, zero shared-memory SDK.
 * Links only against IgH EtherCAT (libethercat.a) + libc/libm/libpthread.
 *
 * Runs a 250 Hz / 1 kHz PREEMPT_RT CiA-402 CSP cyclic loop for 6 or 9 AS715N
 * servo drives with built-in position limits, velocity/accel slewing,
 * following-error watchdog, per-axis hard torque ceiling watchdog, safe
 * zero-jump arming, fault reset, E-stop, HM35 homing, and a tiny dual-stack
 * HTTP/1.1 JSON control server on TCP :9721.
 *
 * Build on RevPi (static libethercat.a):
 *   gcc -O2 -Wall -Wextra -o robot-revpi c/robot_revpi.c /usr/local/lib/libethercat.a -lm -lpthread
 */

#define _GNU_SOURCE
#include <arpa/inet.h>
#include <ecrt.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define MAX_AXES            9
#define AS715N_VENDOR_ID    0x00400000U
#define AS715N_PRODUCT_CODE 0x00000715U
#define MOTOR_CPR           131072.0
#define TWO_PI              6.28318530717958647692

/* Authoritative r0005 (J1..J6) + H-Frame (J7..J9) kinematic/drive tables. */
static double g_gear_ratio[MAX_AXES] = {
    100.0, 100.0, 100.0, 95.45, 100.0, 50.0, 100.0, 100.0, 100.0
};
static double g_sign[MAX_AXES] = {
    -1.0, -1.0, -1.0, 1.0, -1.0, -1.0, 1.0, 1.0, 1.0
};
static double g_max_vel_rad_s[MAX_AXES] = {
    1.3962634, 1.3962634, 1.3962634, 1.3962634, 1.3962634, 1.3962634, 2.2, 2.2, 0.5
};
static double g_max_acc_rad_s2[MAX_AXES] = {
    12.5663706, 12.5663706, 12.5663706, 2.3697713, 12.5663706, 12.5663706, 3.0, 3.0, 1.5
};
static double g_safe_min_rad[MAX_AXES] = {
    -2.80, -1.70, -2.40, -2.90, -2.00, -3.05, -2.50, -2.50, -3.15
};
static double g_safe_max_rad[MAX_AXES] = {
     2.80,  1.70,  2.40,  2.90,  2.00,  3.05,  2.50,  2.50,  3.15
};
static const uint16_t k_r0005_inertia_c00_06[6] = { 442, 800, 337, 550, 35, 227 };

#define FERR_STATIC_RAD     0.02
#define FERR_LAG_S          0.05
#define FERR_TRIP_MS        100.0

#define TORQUE_TRIP_TICKS_DEFAULT 5
#define TORQUE_LIMIT_MIN_PERMILLE 100
#define TORQUE_LIMIT_MAX_PERMILLE 3000

/* Per-axis hard torque ceiling in CiA-402 0x6077 permille of rated torque. */
static int g_max_torque_permille[MAX_AXES] = {
    1200, 1200, 1200, 1000, 900, 900, 1200, 1200, 1200
};
static int g_torque_trip_ticks = TORQUE_TRIP_TICKS_DEFAULT;

static int g_num_axes = 9;
static int g_control_axes = 6;
static bool g_read_only = false;
static bool g_apply_tuning = true;
static char g_bench_name[64] = "jetson-9";
static char g_robot_name[64] = "r0005";
static char g_host_name[64] = "RevPi";

typedef struct {
    unsigned int off_ctrlword;
    unsigned int off_target_pos;
    unsigned int off_mode_op;
    unsigned int off_error_code;
    unsigned int off_statusword;
    unsigned int off_actual_pos;
    unsigned int off_actual_torque;
    unsigned int off_mode_disp;
    unsigned int off_following_err;
    unsigned int off_actual_vel;
} axis_pdo_t;

typedef struct {
    uint16_t statusword;
    uint16_t error_code;
    int8_t   mode_disp;
    int32_t  actual_pos;
    int32_t  actual_vel;
    int16_t  actual_torque;
    int32_t  following_err;
    double   cmd_pos;
    double   cmd_vel;
    double   goal_pos;
    double   hold_at_enable_pos;
    int      fault_reset_ticks;
    int      ferr_over_ticks;
    int      torque_over_ticks;
    int      hm35_state;
    int      hm35_ticks;
    bool     synced;
    bool     op_latched;
} axis_rt_t;

typedef struct {
    pthread_mutex_t lock;
    bool         enable_req;
    bool         estop_active;
    bool         fault_reset_req;
    bool         clear_faults_req;
    bool         clear_drive_faults_req;
    bool         hm35_req;
    double       vel_scale;
    double       max_vel_cap_rad_s;
    double       hold_at_enable[MAX_AXES];
    double       goal_rad[MAX_AXES];
    bool         goal_valid[MAX_AXES];
    int          max_torque_permille[MAX_AXES];
    int          torque_trip_ticks;
    /* Telemetry snapshot written by RT loop */
    axis_rt_t    snap[MAX_AXES];
    uint64_t     cycles;
    unsigned int wkc;
    unsigned int wc_state;
    unsigned int slaves_responding;
    unsigned int al_states;
    bool         all_op_enabled;
    int          fault_count;
    bool         hm35_active;
    unsigned int hm35_done_mask;
    unsigned int hm35_err_mask;
    unsigned int ferr_trip_mask;
    unsigned int torque_fault_mask;
    unsigned int drive_fault_mask;
    int          torque_trip_axis;
    int          torque_trip_permille;
} shared_t;

static volatile sig_atomic_t g_stop = 0;
static shared_t g_sh;

static void on_sig(int s) { (void)s; g_stop = 1; }

static inline double rad_to_counts(int ax, double rad) {
    return g_sign[ax] * rad * ((MOTOR_CPR * g_gear_ratio[ax]) / TWO_PI);
}

static inline double counts_to_rad(int ax, double counts) {
    return g_sign[ax] * (counts / ((MOTOR_CPR * g_gear_ratio[ax]) / TWO_PI));
}

/*
 * Clamp an explicit post-OP motion goal for axis `ax` given its current
 * position `cur_rad`.
 * - Inside [g_safe_min_rad, g_safe_max_rad]: standard clamp to [min, max].
 * - Outside below g_safe_min_rad (e.g. J6 at -189.812 deg / -3.3128 rad):
 *   only allow inward motion in [cur_rad, g_safe_max_rad].
 * - Outside above g_safe_max_rad:
 *   only allow inward motion in [g_safe_min_rad, cur_rad].
 */
static double clamp_goal_inward_rad(int ax, double cur_rad, double req_rad) {
    double lo = g_safe_min_rad[ax];
    double hi = g_safe_max_rad[ax];
    if (cur_rad < lo) {
        lo = cur_rad;
    } else if (cur_rad > hi) {
        hi = cur_rad;
    }
    if (req_rad < lo) return lo;
    if (req_rad > hi) return hi;
    return req_rad;
}

/*
 * CiA-402 fault-state controlword step:
 * - While enable_req is true, NEVER emit 0x0080 (no periodic auto-fault-retry).
 *   Latch the drive fault bit and force cw = 0x0000 until explicitly disabled
 *   and cleared.
 * - While enable_req is false, allow only a bounded explicit fault_reset_ticks
 *   pulse requested by reset/clear_faults.
 */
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

static int clamp_torque_limit(int v) {
    if (v < TORQUE_LIMIT_MIN_PERMILLE) return TORQUE_LIMIT_MIN_PERMILLE;
    if (v > TORQUE_LIMIT_MAX_PERMILLE) return TORQUE_LIMIT_MAX_PERMILLE;
    return v;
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
    max_torque_permille = clamp_torque_limit(max_torque_permille);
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

static void parse_max_torque_env_str(const char *raw, int out[MAX_AXES]) {
    if (!raw || !*raw) return;
    int parsed[MAX_AXES];
    int cnt = 0;
    const char *p = raw;
    while (*p && cnt < MAX_AXES) {
        while (*p == ' ' || *p == '\t' || *p == ',') p++;
        if (!*p) break;
        char *end = NULL;
        long val = strtol(p, &end, 10);
        if (end == p) break;
        parsed[cnt++] = clamp_torque_limit((int)val);
        p = end;
    }
    if (cnt == 1) {
        for (int i = 0; i < MAX_AXES; i++) out[i] = parsed[0];
    } else if (cnt > 1) {
        for (int i = 0; i < cnt; i++) out[i] = parsed[i];
    }
}

static void load_torque_watchdog_env(void) {
    const char *env_max = getenv("DIALTONE_ROBOT_MAX_TORQUE_PERMILLE");
    if (env_max && *env_max) {
        parse_max_torque_env_str(env_max, g_max_torque_permille);
    }
    const char *env_ticks = getenv("DIALTONE_ROBOT_TORQUE_TRIP_TICKS");
    if (env_ticks && *env_ticks) {
        int ticks = atoi(env_ticks);
        if (ticks < 1) ticks = 1;
        if (ticks > 1000) ticks = 1000;
        g_torque_trip_ticks = ticks;
    }
}

static uint64_t mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint64_t real_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void slew_axis(axis_rt_t *st, double target_cnt, double max_vel_cps, double max_acc_cps2, double dt) {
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

/* ---------- Minimal JSON helpers (zero external deps) ---------- */

static const char *json_find_key(const char *json, const char *key) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (!p) return NULL;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ':') p++;
    return p;
}

static bool json_get_string(const char *json, const char *key, char *out, size_t cap) {
    const char *p = json_find_key(json, key);
    if (!p || *p != '"') return false;
    p++;
    size_t n = 0;
    while (*p && *p != '"' && n + 1 < cap) {
        if (*p == '\\' && p[1]) p++;
        out[n++] = *p++;
    }
    out[n] = '\0';
    return (*p == '"');
}

static bool json_get_double(const char *json, const char *key, double *out) {
    const char *p = json_find_key(json, key);
    if (!p) return false;
    char *end = NULL;
    double v = strtod(p, &end);
    if (end == p || !isfinite(v)) return false;
    *out = v;
    return true;
}

static int json_get_double_array(const char *json, const char *key, double *out, int max_n) {
    const char *p = json_find_key(json, key);
    if (!p || *p != '[') return -1;
    p++;
    int cnt = 0;
    while (*p && *p != ']' && cnt < max_n) {
        while (*p == ' ' || *p == '\t' || *p == ',' || *p == '\r' || *p == '\n') p++;
        if (*p == ']') break;
        char *end = NULL;
        double v = strtod(p, &end);
        if (end == p || !isfinite(v)) return -1;
        out[cnt++] = v;
        p = end;
    }
    return cnt;
}

static const char *al_state_str(unsigned int al, bool all_op) {
    switch (al) {
    case 1: return "INIT";
    case 2: return "PREOP";
    case 4: return "SAFEOP";
    case 8: return "OP";
    default: return all_op ? "OP" : "PREOP";
    }
}

static int build_telemetry_json(char *buf, size_t cap) {
    pthread_mutex_lock(&g_sh.lock);
    axis_rt_t snap[MAX_AXES];
    memcpy(snap, g_sh.snap, sizeof(snap));
    bool enable_req = g_sh.enable_req;
    bool estop = g_sh.estop_active;
    double vel_scale = g_sh.vel_scale;
    double max_vel = g_sh.max_vel_cap_rad_s;
    uint64_t cycles = g_sh.cycles;
    unsigned int wkc = g_sh.wkc;
    unsigned int al = g_sh.al_states;
    bool all_op = g_sh.all_op_enabled;
    int faults = g_sh.fault_count;
    bool hm35_act = g_sh.hm35_active;
    unsigned int hm35_done = g_sh.hm35_done_mask;
    unsigned int hm35_err = g_sh.hm35_err_mask;
    unsigned int ferr_mask = g_sh.ferr_trip_mask;
    unsigned int trq_mask = g_sh.torque_fault_mask;
    unsigned int drv_fault_mask = g_sh.drive_fault_mask;
    int trq_axis = g_sh.torque_trip_axis;
    int trq_permille = g_sh.torque_trip_permille;
    int max_trq[MAX_AXES];
    memcpy(max_trq, g_sh.max_torque_permille, sizeof(max_trq));
    pthread_mutex_unlock(&g_sh.lock);

    const char *al_s = al_state_str(al, all_op);
    int off = snprintf(
        buf, cap,
        "{\"ok\":true,\"transport\":\"dialtone-robot-c\",\"host\":\"%s\",\"robot\":\"%s\","
        "\"bench\":\"%s\",\"num_axes\":%d,\"control_axes\":%d,\"expected_wkc\":%d,"
        "\"read_only\":%s,\"cycles\":%llu,\"working_counter\":%u,\"al_states\":%u,"
        "\"all_op_enabled\":%s,\"drives_enabled\":%s,\"estop_active\":%s,\"fault_count\":%d,"
        "\"hm35_active\":%s,\"hm35_done_mask\":%u,\"hm35_err_mask\":%u,\"ferr_trip_mask\":%u,"
        "\"torque_fault_mask\":%u,\"drive_fault_mask\":%u,\"torque_trip_axis\":%d,\"torque_trip_permille\":%d,"
        "\"vel_scale\":%.4f,\"max_vel_rad_s\":%.4f,\"max_torque_permille\":[",
        g_host_name, g_robot_name, g_bench_name, g_num_axes, g_control_axes, g_num_axes * 3,
        g_read_only ? "true" : "false", (unsigned long long)cycles, wkc, al,
        all_op ? "true" : "false", enable_req ? "true" : "false",
        estop ? "true" : "false", faults,
        hm35_act ? "true" : "false", hm35_done, hm35_err, ferr_mask,
        trq_mask, drv_fault_mask, trq_axis, trq_permille,
        vel_scale, max_vel
    );
    for (int i = 0; i < g_num_axes && off < (int)cap - 64; i++) {
        off += snprintf(buf + off, cap - (size_t)off, "%s%d", i ? "," : "", max_trq[i]);
    }
    off += snprintf(buf + off, cap - (size_t)off, "],\"actual_rad\":[");
    for (int i = 0; i < g_num_axes && off < (int)cap - 64; i++) {
        double rad = counts_to_rad(i, (double)snap[i].actual_pos);
        off += snprintf(buf + off, cap - (size_t)off, "%s%.6f", i ? "," : "", rad);
    }
    off += snprintf(buf + off, cap - (size_t)off, "],\"axes\":[");
    for (int i = 0; i < g_num_axes && off < (int)cap - 240; i++) {
        double rad = counts_to_rad(i, (double)snap[i].actual_pos);
        double deg = rad * (180.0 / 3.14159265358979323846);
        double tgt = counts_to_rad(i, snap[i].goal_pos);
        double ferr = counts_to_rad(i, (double)snap[i].following_err);
        off += snprintf(
            buf + off, cap - (size_t)off,
            "%s{\"slave\":%d,\"axis\":%d,\"name\":\"J%d\",\"al_state\":\"%s\","
            "\"sw\":%u,\"err\":%u,\"trq\":%d,\"pos\":%d,\"actual_rad\":%.6f,"
            "\"actual_deg\":%.3f,\"target_rad\":%.6f,\"following_err_rad\":%.6f}",
            i ? "," : "", i, i + 1, i + 1, al_s,
            (unsigned int)snap[i].statusword, (unsigned int)snap[i].error_code,
            (int)snap[i].actual_torque, (int)snap[i].actual_pos,
            rad, deg, tgt, ferr
        );
    }
    off += snprintf(buf + off, cap - (size_t)off, "]}\n");
    return off;
}

static int handle_cmd_json(const char *body, char *resp, size_t cap) {
    char op[48] = {0};
    if (!json_get_string(body, "op", op, sizeof(op))) {
        return snprintf(resp, cap, "{\"ok\":false,\"error\":\"missing op\"}\n");
    }

    if (strcmp(op, "estop") == 0) {
        pthread_mutex_lock(&g_sh.lock);
        g_sh.estop_active = true;
        g_sh.enable_req = false;
        for (int i = 0; i < g_num_axes; i++) {
            double act = counts_to_rad(i, (double)g_sh.snap[i].actual_pos);
            g_sh.hold_at_enable[i] = act;
            g_sh.goal_rad[i] = act;
            g_sh.goal_valid[i] = false;
        }
        pthread_mutex_unlock(&g_sh.lock);
        return snprintf(resp, cap, "{\"ok\":true,\"op\":\"estop\",\"estop_active\":true}\n");
    }
    if (strcmp(op, "clear_estop") == 0) {
        pthread_mutex_lock(&g_sh.lock);
        g_sh.estop_active = false;
        g_sh.enable_req = false;
        for (int i = 0; i < g_num_axes; i++) {
            double act = counts_to_rad(i, (double)g_sh.snap[i].actual_pos);
            g_sh.hold_at_enable[i] = act;
            g_sh.goal_rad[i] = act;
            g_sh.goal_valid[i] = false;
        }
        pthread_mutex_unlock(&g_sh.lock);
        return snprintf(resp, cap, "{\"ok\":true,\"op\":\"clear_estop\",\"estop_active\":false}\n");
    }
    if (strcmp(op, "disable") == 0) {
        pthread_mutex_lock(&g_sh.lock);
        g_sh.enable_req = false;
        g_sh.clear_faults_req = true;
        g_sh.ferr_trip_mask = 0;
        g_sh.torque_fault_mask = 0;
        g_sh.torque_trip_axis = 0;
        g_sh.torque_trip_permille = 0;
        for (int i = 0; i < g_num_axes; i++) {
            double act = counts_to_rad(i, (double)g_sh.snap[i].actual_pos);
            g_sh.hold_at_enable[i] = act;
            g_sh.goal_rad[i] = act;
            g_sh.goal_valid[i] = false;
        }
        pthread_mutex_unlock(&g_sh.lock);
        return snprintf(resp, cap, "{\"ok\":true,\"op\":\"disable\",\"drives_enabled\":false}\n");
    }

    if (g_read_only) {
        return snprintf(resp, cap, "{\"ok\":false,\"error\":\"read_only mode active\"}\n");
    }

    if (strcmp(op, "reset") == 0 || strcmp(op, "clear_faults") == 0) {
        pthread_mutex_lock(&g_sh.lock);
        g_sh.estop_active = false;
        g_sh.enable_req = false;
        g_sh.fault_reset_req = true;
        g_sh.clear_faults_req = true;
        g_sh.clear_drive_faults_req = true;
        g_sh.ferr_trip_mask = 0;
        g_sh.torque_fault_mask = 0;
        g_sh.drive_fault_mask = 0;
        g_sh.torque_trip_axis = 0;
        g_sh.torque_trip_permille = 0;
        for (int i = 0; i < g_num_axes; i++) {
            /* Never clamp actual_pos into [g_safe_min_rad, g_safe_max_rad]. */
            double act = counts_to_rad(i, (double)g_sh.snap[i].actual_pos);
            g_sh.hold_at_enable[i] = act;
            g_sh.goal_rad[i] = act;
            g_sh.goal_valid[i] = false;
        }
        pthread_mutex_unlock(&g_sh.lock);
        return snprintf(resp, cap, "{\"ok\":true,\"op\":\"%s\"}\n", op);
    }
    if (strcmp(op, "enable") == 0) {
        pthread_mutex_lock(&g_sh.lock);
        if (g_sh.estop_active) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"estop active\"}\n");
        }
        if (g_sh.torque_fault_mask != 0) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"torque fault active; send clear_faults or disable first\"}\n");
        }
        if (g_sh.drive_fault_mask != 0 || g_sh.fault_count > 0) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"drive fault active; send disable and clear_faults first\"}\n");
        }
        /* Latch exact current actual encoder position without clamping and keep
         * goal_valid = false -> zero motion on re-enable even outside soft limits. */
        for (int i = 0; i < g_num_axes; i++) {
            double act = counts_to_rad(i, (double)g_sh.snap[i].actual_pos);
            g_sh.hold_at_enable[i] = act;
            g_sh.goal_rad[i] = act;
            g_sh.goal_valid[i] = false;
        }
        g_sh.enable_req = true;
        pthread_mutex_unlock(&g_sh.lock);
        return snprintf(resp, cap, "{\"ok\":true,\"op\":\"enable\",\"drives_enabled\":true}\n");
    }
    if (strcmp(op, "limits") == 0) {
        double v;
        double trq_arr[MAX_AXES];
        int trq_n = json_get_double_array(body, "max_torque_permille", trq_arr, MAX_AXES);
        pthread_mutex_lock(&g_sh.lock);
        if (json_get_double(body, "vel_scale", &v)) {
            if (v < 0.02) v = 0.02;
            if (v > 0.50) v = 0.50;
            g_sh.vel_scale = v;
        }
        if (json_get_double(body, "max_vel_rad_s", &v)) {
            if (v < 0.02) v = 0.02;
            if (v > 0.35) v = 0.35;
            g_sh.max_vel_cap_rad_s = v;
        }
        if (trq_n > 0) {
            for (int i = 0; i < trq_n; i++) {
                g_sh.max_torque_permille[i] = clamp_torque_limit((int)llround(trq_arr[i]));
            }
        } else if (json_get_double(body, "max_torque_permille", &v)) {
            int lim = clamp_torque_limit((int)llround(v));
            for (int i = 0; i < MAX_AXES; i++) g_sh.max_torque_permille[i] = lim;
        }
        if (json_get_double(body, "torque_trip_ticks", &v)) {
            int ticks = (int)llround(v);
            if (ticks < 1) ticks = 1;
            if (ticks > 1000) ticks = 1000;
            g_sh.torque_trip_ticks = ticks;
        }
        double vs = g_sh.vel_scale, mv = g_sh.max_vel_cap_rad_s;
        int tt = g_sh.torque_trip_ticks;
        pthread_mutex_unlock(&g_sh.lock);
        return snprintf(resp, cap,
            "{\"ok\":true,\"op\":\"limits\",\"vel_scale\":%.4f,\"max_vel_rad_s\":%.4f,\"torque_trip_ticks\":%d}\n",
            vs, mv, tt);
    }
    if (strcmp(op, "move") == 0) {
        double q[MAX_AXES];
        int n = json_get_double_array(body, "q", q, MAX_AXES);
        if (n != g_control_axes && n != g_num_axes) {
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"expected %d or %d joint angles\"}\n",
                            g_control_axes, g_num_axes);
        }
        pthread_mutex_lock(&g_sh.lock);
        if (g_sh.estop_active) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"estop active\"}\n");
        }
        if (g_sh.torque_fault_mask != 0) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"torque fault active; send clear_faults or disable first\"}\n");
        }
        if (g_sh.drive_fault_mask != 0) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"drive fault active; send disable and clear_faults first\"}\n");
        }
        if (!g_sh.enable_req || !g_sh.all_op_enabled) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"drives not in OP; enable and wait for OP before move\"}\n");
        }
        int apply_n = (n < g_control_axes) ? n : g_control_axes;
        for (int i = 0; i < apply_n; i++) {
            double cur_rad = counts_to_rad(i, g_sh.snap[i].cmd_pos);
            g_sh.goal_rad[i] = clamp_goal_inward_rad(i, cur_rad, q[i]);
            g_sh.goal_valid[i] = true;
        }
        /* Axes >= g_control_axes (e.g. J7..J9 when control_axes=6) stay strictly held! */
        pthread_mutex_unlock(&g_sh.lock);
        return snprintf(resp, cap, "{\"ok\":true,\"op\":\"move\",\"applied_axes\":%d}\n", apply_n);
    }
    if (strcmp(op, "home_hm35") == 0) {
        pthread_mutex_lock(&g_sh.lock);
        if (g_sh.estop_active) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"estop active\"}\n");
        }
        if (g_sh.torque_fault_mask != 0) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"torque fault active; send clear_faults or disable first\"}\n");
        }
        if (g_sh.drive_fault_mask != 0 || g_sh.fault_count > 0) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"drive fault active; send disable and clear_faults first\"}\n");
        }
        if (!g_sh.enable_req) {
            pthread_mutex_unlock(&g_sh.lock);
            return snprintf(resp, cap, "{\"ok\":false,\"error\":\"drives not enabled; send enable before home_hm35\"}\n");
        }
        for (int i = 0; i < g_num_axes; i++) {
            double act = counts_to_rad(i, (double)g_sh.snap[i].actual_pos);
            g_sh.hold_at_enable[i] = act;
            g_sh.goal_rad[i] = act;
            g_sh.goal_valid[i] = false;
        }
        /* Never auto-enable drives inside home_hm35. */
        g_sh.hm35_req = true;
        pthread_mutex_unlock(&g_sh.lock);
        return snprintf(resp, cap, "{\"ok\":true,\"op\":\"home_hm35\"}\n");
    }

    return snprintf(resp, cap, "{\"ok\":false,\"error\":\"unknown op\"}\n");
}

/* ---------- Minimal dual-stack HTTP/1.1 control server ---------- */

static void send_all(int fd, const char *data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(fd, data + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) break;
        sent += (size_t)n;
    }
}

static void handle_http_client(int cfd) {
    struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
    setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    char req[8192];
    ssize_t total = 0;
    char *hdr_end = NULL;
    size_t content_len = 0;
    while (total < (ssize_t)sizeof(req) - 1) {
        ssize_t n = recv(cfd, req + total, sizeof(req) - 1 - (size_t)total, 0);
        if (n <= 0) break;
        total += n;
        req[total] = '\0';
        if (!hdr_end) {
            hdr_end = strstr(req, "\r\n\r\n");
            if (hdr_end) {
                const char *cl = strcasestr(req, "Content-Length:");
                if (cl && cl < hdr_end) content_len = (size_t)strtoul(cl + 15, NULL, 10);
            }
        }
        if (hdr_end) {
            size_t have_body = (size_t)(req + total - (hdr_end + 4));
            if (have_body >= content_len) break;
        }
    }
    if (total <= 0 || !hdr_end) { close(cfd); return; }

    char method[16] = {0}, path[128] = {0};
    sscanf(req, "%15s %127s", method, path);
    const char *body = hdr_end + 4;

    char out[16384];
    int status = 200;
    int body_len = 0;
    if (strcmp(method, "GET") == 0 && strncmp(path, "/telemetry", 10) == 0) {
        body_len = build_telemetry_json(out, sizeof(out));
    } else if (strcmp(method, "GET") == 0 && strncmp(path, "/health", 7) == 0) {
        body_len = snprintf(out, sizeof(out),
            "{\"ok\":true,\"role\":\"revpi\",\"host\":\"%s\",\"bench\":\"%s\",\"num_axes\":%d,\"control_axes\":%d,\"read_only\":%s}\n",
            g_host_name, g_bench_name, g_num_axes, g_control_axes, g_read_only ? "true" : "false");
    } else if (strcmp(method, "POST") == 0 && strncmp(path, "/cmd", 4) == 0) {
        body_len = handle_cmd_json(body, out, sizeof(out));
    } else {
        status = 404;
        body_len = snprintf(out, sizeof(out), "{\"ok\":false,\"error\":\"not found\"}\n");
    }

    char hdr[512];
    int hlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 %d %s\r\n"
        "Content-Type: application/json\r\n"
        "Content-Length: %d\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n",
        status, status == 200 ? "OK" : "Not Found", body_len);
    send_all(cfd, hdr, (size_t)hlen);
    send_all(cfd, out, (size_t)body_len);
    close(cfd);
}

static void *http_thread(void *arg) {
    int port = *(int *)arg;
    int sfd = socket(AF_INET6, SOCK_STREAM, 0);
    if (sfd < 0) { perror("socket"); return NULL; }
    int yes = 1, no = 0;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    setsockopt(sfd, IPPROTO_IPV6, IPV6_V6ONLY, &no, sizeof(no)); /* dual-stack IPv4 + IPv6 link-local */

    struct sockaddr_in6 addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin6_family = AF_INET6;
    addr.sin6_addr = in6addr_any;
    addr.sin6_port = htons((uint16_t)port);
    if (bind(sfd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        perror("bind"); close(sfd); return NULL;
    }
    if (listen(sfd, 16) != 0) {
        perror("listen"); close(sfd); return NULL;
    }
    fprintf(stderr, "[robot-revpi] HTTP control listening on [::]:%d (IPv4+IPv6)\n", port);

    while (!g_stop) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(sfd, &rfds);
        struct timeval tv = { .tv_sec = 0, .tv_usec = 200000 };
        int r = select(sfd + 1, &rfds, NULL, NULL, &tv);
        if (r > 0 && FD_ISSET(sfd, &rfds)) {
            int cfd = accept(sfd, NULL, NULL);
            if (cfd >= 0) {
                setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
                handle_http_client(cfd);
            }
        }
    }
    close(sfd);
    return NULL;
}

int main(int argc, char **argv) {
    int port = 9721;
    uint64_t cycle_ns = 4000000ULL; /* 250 Hz */
    gethostname(g_host_name, sizeof(g_host_name) - 1);

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--axes") == 0 && i + 1 < argc) {
            g_num_axes = atoi(argv[++i]);
            if (g_num_axes < 1) g_num_axes = 1;
            if (g_num_axes > MAX_AXES) g_num_axes = MAX_AXES;
        } else if (strcmp(argv[i], "--control-axes") == 0 && i + 1 < argc) {
            g_control_axes = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--bench") == 0 && i + 1 < argc) {
            snprintf(g_bench_name, sizeof(g_bench_name), "%s", argv[++i]);
        } else if (strcmp(argv[i], "--robot") == 0 && i + 1 < argc) {
            snprintf(g_robot_name, sizeof(g_robot_name), "%s", argv[++i]);
        } else if (strcmp(argv[i], "--cycle-us") == 0 && i + 1 < argc) {
            cycle_ns = (uint64_t)strtoull(argv[++i], NULL, 10) * 1000ULL;
        } else if (strcmp(argv[i], "--read-only") == 0) {
            g_read_only = true;
            g_apply_tuning = false;
        } else if (strcmp(argv[i], "--no-tuning") == 0) {
            g_apply_tuning = false;
        } else {
            fprintf(stderr, "usage: robot-revpi [--port 9721] [--axes 6|9] [--control-axes 6] [--bench NAME] [--robot r0005] [--read-only]\n");
            return 2;
        }
    }
    if (g_control_axes < 1 || g_control_axes > g_num_axes) g_control_axes = g_num_axes;

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    load_torque_watchdog_env();
    memset(&g_sh, 0, sizeof(g_sh));
    pthread_mutex_init(&g_sh.lock, NULL);
    g_sh.vel_scale = 0.20;
    g_sh.max_vel_cap_rad_s = 0.20;
    memcpy(g_sh.max_torque_permille, g_max_torque_permille, sizeof(g_sh.max_torque_permille));
    g_sh.torque_trip_ticks = g_torque_trip_ticks;

    ec_master_t *master = ecrt_request_master(0);
    if (!master) { fprintf(stderr, "[robot-revpi] ecrt_request_master(0) failed\n"); return 1; }
    ec_domain_t *domain = ecrt_master_create_domain(master);
    if (!domain) { fprintf(stderr, "[robot-revpi] create_domain failed\n"); ecrt_release_master(master); return 1; }

    ec_slave_config_t *sc[MAX_AXES];
    axis_pdo_t off[MAX_AXES];
    ec_pdo_entry_reg_t regs[MAX_AXES * 10 + 1];
    int ri = 0;

    for (int i = 0; i < g_num_axes; i++) {
        sc[i] = ecrt_master_slave_config(master, 0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE);
        if (!sc[i]) { fprintf(stderr, "[robot-revpi] slave_config %d failed\n", i); ecrt_release_master(master); return 1; }
        ecrt_slave_config_dc(sc[i], 0x0300, (uint32_t)cycle_ns, (int32_t)(cycle_ns / 2), 0, 0);
        if (!g_read_only) {
            ecrt_slave_config_sdo8(sc[i], 0x6098, 0x00, 35);
            ecrt_slave_config_sdo32(sc[i], 0x607C, 0x00, 0);
            ecrt_slave_config_sdo16(sc[i], 0x2013, 0x11, 1);
            if (g_apply_tuning && i < 6) {
                ecrt_slave_config_sdo16(sc[i], 0x2000, 0x07, k_r0005_inertia_c00_06[i]);
                if (i == 5) ecrt_slave_config_sdo16(sc[i], 0x2000, 0x06, 15);
            }
        }
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x6040, 0x00, &off[i].off_ctrlword, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x607A, 0x00, &off[i].off_target_pos, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x6060, 0x00, &off[i].off_mode_op, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x603F, 0x00, &off[i].off_error_code, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x6041, 0x00, &off[i].off_statusword, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x6064, 0x00, &off[i].off_actual_pos, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x6077, 0x00, &off[i].off_actual_torque, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x6061, 0x00, &off[i].off_mode_disp, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x60F4, 0x00, &off[i].off_following_err, NULL};
        regs[ri++] = (ec_pdo_entry_reg_t){0, (uint16_t)i, AS715N_VENDOR_ID, AS715N_PRODUCT_CODE, 0x606C, 0x00, &off[i].off_actual_vel, NULL};
    }
    memset(&regs[ri], 0, sizeof(regs[ri]));

    if (ecrt_domain_reg_pdo_entry_list(domain, regs)) {
        fprintf(stderr, "[robot-revpi] reg_pdo_entry_list failed\n"); ecrt_release_master(master); return 1;
    }
    ecrt_master_select_reference_clock(master, sc[0]);
    if (ecrt_master_activate(master)) {
        fprintf(stderr, "[robot-revpi] master_activate failed\n"); ecrt_release_master(master); return 1;
    }
    uint8_t *pd = ecrt_domain_data(domain);
    if (!pd) { ecrt_release_master(master); return 1; }

    mlockall(MCL_CURRENT | MCL_FUTURE);
    struct sched_param sp = { .sched_priority = 60 };
    sched_setscheduler(0, SCHED_FIFO, &sp);

    pthread_t htid;
    if (pthread_create(&htid, NULL, http_thread, &port) != 0) {
        perror("pthread_create"); ecrt_release_master(master); return 1;
    }

    fprintf(stderr, "[robot-revpi] active: %d axes (ctrl %d) @ %.0f Hz bench=%s read_only=%s\n",
            g_num_axes, g_control_axes, 1e9 / (double)cycle_ns, g_bench_name, g_read_only ? "true" : "false");

    axis_rt_t st[MAX_AXES];
    memset(st, 0, sizeof(st));
    double dt = (double)cycle_ns * 1e-9;
    int ferr_trip_ticks = (int)ceil((FERR_TRIP_MS * 1e-3) / dt);
    if (ferr_trip_ticks < 1) ferr_trip_ticks = 1;

    uint64_t wakeup = mono_ns() + cycle_ns;
    uint64_t cycle = 0;
    unsigned int hm35_done = 0, hm35_err = 0, ferr_mask = 0;
    unsigned int torque_fault_mask = 0, drive_fault_mask = 0;
    int torque_trip_axis = 0, torque_trip_permille = 0;

    while (!g_stop) {
        struct timespec wts = { .tv_sec = (time_t)(wakeup / 1000000000ULL), .tv_nsec = (long)(wakeup % 1000000000ULL) };
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wts, NULL);
        wakeup += cycle_ns;
        cycle++;

        ecrt_master_receive(master);
        ecrt_domain_process(domain);

        ec_domain_state_t ds;
        ec_master_state_t ms;
        ecrt_domain_state(domain, &ds);
        ecrt_master_state(master, &ms);

        pthread_mutex_lock(&g_sh.lock);
        bool enable_req = (!g_read_only) && g_sh.enable_req && !g_sh.estop_active;
        bool estop = g_sh.estop_active;
        bool fault_pulse = (!g_read_only) && g_sh.fault_reset_req;
        g_sh.fault_reset_req = false;
        bool clear_faults_pulse = g_sh.clear_faults_req;
        g_sh.clear_faults_req = false;
        bool clear_drive_faults_pulse = g_sh.clear_drive_faults_req;
        g_sh.clear_drive_faults_req = false;
        bool hm35_start = (!g_read_only) && g_sh.hm35_req;
        g_sh.hm35_req = false;
        double vel_scale = g_sh.vel_scale;
        double max_vel_cap = g_sh.max_vel_cap_rad_s;
        int max_trq[MAX_AXES];
        memcpy(max_trq, g_sh.max_torque_permille, sizeof(max_trq));
        int torque_trip_ticks = g_sh.torque_trip_ticks;
        double req_rad[MAX_AXES];
        bool req_valid[MAX_AXES];
        memcpy(req_rad, g_sh.goal_rad, sizeof(req_rad));
        memcpy(req_valid, g_sh.goal_valid, sizeof(req_valid));
        pthread_mutex_unlock(&g_sh.lock);

        if ((!enable_req && !estop) || clear_faults_pulse) {
            if (ferr_mask != 0) {
                for (int i = 0; i < g_num_axes; i++) st[i].ferr_over_ticks = 0;
                ferr_mask = 0;
            }
            if (torque_fault_mask != 0 || torque_trip_axis != 0) {
                for (int i = 0; i < g_num_axes; i++) st[i].torque_over_ticks = 0;
                torque_fault_mask = 0;
                torque_trip_axis = 0;
                torque_trip_permille = 0;
            }
        }
        if (clear_drive_faults_pulse && !enable_req) {
            drive_fault_mask = 0;
        }
        if (hm35_start && enable_req) {
            hm35_done = 0; hm35_err = 0;
            for (int i = 0; i < g_num_axes; i++) { st[i].hm35_state = 1; st[i].hm35_ticks = 0; }
        }

        bool all_op = (ds.wc_state == EC_WC_COMPLETE && ms.slaves_responding >= (unsigned int)g_num_axes);
        int fault_count = 0;
        bool any_hm35 = false;
        uint16_t cw_out[MAX_AXES];
        int8_t mode_out[MAX_AXES];

        for (int i = 0; i < g_num_axes; i++) {
            st[i].error_code    = EC_READ_U16(pd + off[i].off_error_code);
            st[i].statusword    = EC_READ_U16(pd + off[i].off_statusword);
            st[i].actual_pos    = EC_READ_S32(pd + off[i].off_actual_pos);
            st[i].actual_torque = EC_READ_S16(pd + off[i].off_actual_torque);
            st[i].mode_disp     = EC_READ_S8 (pd + off[i].off_mode_disp);
            st[i].following_err = EC_READ_S32(pd + off[i].off_following_err);
            st[i].actual_vel    = EC_READ_S32(pd + off[i].off_actual_vel);

            if (!st[i].synced && ds.wc_state == EC_WC_COMPLETE) {
                st[i].cmd_pos = (double)st[i].actual_pos;
                st[i].goal_pos = (double)st[i].actual_pos;
                st[i].hold_at_enable_pos = (double)st[i].actual_pos;
                st[i].cmd_vel = 0.0;
                st[i].op_latched = false;
                st[i].synced = true;
            }
            if (fault_pulse && !enable_req) st[i].fault_reset_ticks = 40;

            uint16_t sw = st[i].statusword;
            bool is_fault = (sw & 0x0008) != 0;
            bool is_sw_dis = (sw & 0x004F) == 0x0040;
            bool is_ready  = (sw & 0x006F) == 0x0021;
            bool is_sw_on  = (sw & 0x006F) == 0x0023;
            bool is_op     = (sw & 0x006F) == 0x0027;

            if (is_fault) fault_count++;
            if (!is_op) all_op = false;

            uint16_t cw = 0x0000;
            int8_t mode = 8;

            if (g_read_only || ds.wc_state != EC_WC_COMPLETE || estop ||
                ferr_mask != 0 || torque_fault_mask != 0 || drive_fault_mask != 0) {
                cw = 0x0000;
                st[i].cmd_pos = (double)st[i].actual_pos;
                st[i].goal_pos = (double)st[i].actual_pos;
                st[i].hold_at_enable_pos = (double)st[i].actual_pos;
                st[i].cmd_vel = 0.0;
                st[i].hm35_state = 0;
                st[i].op_latched = false;
                st[i].torque_over_ticks = 0;
                st[i].fault_reset_ticks = 0;
            } else if (is_fault) {
                st[i].cmd_pos = (double)st[i].actual_pos;
                st[i].goal_pos = (double)st[i].actual_pos;
                st[i].hold_at_enable_pos = (double)st[i].actual_pos;
                st[i].cmd_vel = 0.0;
                st[i].hm35_state = 0;
                st[i].op_latched = false;
                bool newly_latched = false;
                cw = fault_controlword_step(
                    i, enable_req, &st[i].fault_reset_ticks, &drive_fault_mask, &newly_latched);
                if (newly_latched) {
                    fprintf(stderr,
                            "[robot-revpi] DRIVE FAULT while enabled on J%d: sw=0x%04x err=0x%04x (latched off)\n",
                            i + 1, (unsigned int)sw, (unsigned int)st[i].error_code);
                }
            } else if (!enable_req) {
                st[i].cmd_pos = (double)st[i].actual_pos;
                st[i].goal_pos = (double)st[i].actual_pos;
                st[i].hold_at_enable_pos = (double)st[i].actual_pos;
                st[i].cmd_vel = 0.0;
                st[i].hm35_state = 0;
                st[i].op_latched = false;
                cw = is_op ? 0x0007 : 0x0006;
            } else if (is_sw_dis) {
                st[i].cmd_pos = (double)st[i].actual_pos;
                st[i].goal_pos = st[i].cmd_pos;
                st[i].hold_at_enable_pos = st[i].cmd_pos;
                st[i].cmd_vel = 0.0;
                st[i].op_latched = false;
                cw = 0x0006;
            } else if (is_ready) {
                st[i].cmd_pos = (double)st[i].actual_pos;
                st[i].goal_pos = st[i].cmd_pos;
                st[i].hold_at_enable_pos = st[i].cmd_pos;
                st[i].cmd_vel = 0.0;
                st[i].op_latched = false;
                cw = 0x0007;
            } else if (is_sw_on) {
                st[i].cmd_pos = (double)st[i].actual_pos;
                st[i].goal_pos = st[i].cmd_pos;
                st[i].hold_at_enable_pos = st[i].cmd_pos;
                st[i].cmd_vel = 0.0;
                st[i].op_latched = false;
                cw = 0x000F;
            } else if (is_op) {
                if (!st[i].op_latched) {
                    /* Latch exact actual_pos on OP entry: zero clamping, zero slew. */
                    st[i].hold_at_enable_pos = (double)st[i].actual_pos;
                    st[i].cmd_pos = st[i].hold_at_enable_pos;
                    st[i].goal_pos = st[i].hold_at_enable_pos;
                    st[i].cmd_vel = 0.0;
                    st[i].op_latched = true;
                }
                if (st[i].hm35_state > 0) {
                    st[i].cmd_pos = (double)st[i].actual_pos;
                    st[i].goal_pos = st[i].cmd_pos;
                    st[i].hold_at_enable_pos = st[i].cmd_pos;
                    st[i].cmd_vel = 0.0;
                    st[i].hm35_ticks++;
                    if (st[i].hm35_state == 1) {
                        mode = 6; cw = 0x000F;
                        if (st[i].mode_disp == 6 && st[i].hm35_ticks >= 5) { st[i].hm35_state = 2; st[i].hm35_ticks = 0; }
                        else if (st[i].hm35_ticks > 500) { hm35_err |= (1U << i); st[i].hm35_state = 4; st[i].hm35_ticks = 0; }
                    } else if (st[i].hm35_state == 2) {
                        mode = 6; cw = 0x001F;
                        if (sw & 0x2000) { hm35_err |= (1U << i); st[i].hm35_state = 3; st[i].hm35_ticks = 0; }
                        else if (st[i].hm35_ticks >= 5 && (sw & 0x1000) && (sw & 0x0400)) { hm35_done |= (1U << i); st[i].hm35_state = 3; st[i].hm35_ticks = 0; }
                        else if (st[i].hm35_ticks > 500) { if ((sw & 0x1000) || abs(st[i].actual_pos) < 500) hm35_done |= (1U << i); else hm35_err |= (1U << i); st[i].hm35_state = 3; st[i].hm35_ticks = 0; }
                    } else if (st[i].hm35_state == 3) {
                        mode = 6; cw = 0x000F;
                        if (st[i].hm35_ticks >= 10) { st[i].hm35_state = 4; st[i].hm35_ticks = 0; }
                    } else {
                        mode = 8; cw = 0x000F;
                        if (st[i].mode_disp == 8 && st[i].hm35_ticks >= 5) { st[i].hm35_state = 0; }
                    }
                    if (st[i].hm35_state > 0) any_hm35 = true;
                } else {
                    cw = 0x000F;
                    if (!req_valid[i] || i >= g_control_axes) {
                        /* Zero motion on re-enable: hold exact latched position with zero
                         * slew and zero clamping even outside [g_safe_min_rad, g_safe_max_rad]. */
                        st[i].goal_pos = st[i].hold_at_enable_pos;
                        st[i].cmd_pos = st[i].hold_at_enable_pos;
                        st[i].cmd_vel = 0.0;
                    } else {
                        double cmd_rad = counts_to_rad(i, st[i].cmd_pos);
                        if ((cmd_rad < g_safe_min_rad[i] && req_rad[i] <= cmd_rad) ||
                            (cmd_rad > g_safe_max_rad[i] && req_rad[i] >= cmd_rad)) {
                            st[i].goal_pos = st[i].cmd_pos;
                        } else {
                            double safe_rad = clamp_goal_inward_rad(i, cmd_rad, req_rad[i]);
                            st[i].goal_pos = rad_to_counts(i, safe_rad);
                        }
                        double cpr_rad = (MOTOR_CPR * g_gear_ratio[i]) / TWO_PI;
                        double eff_vel = fmin(g_max_vel_rad_s[i] * vel_scale, max_vel_cap);
                        double eff_acc = g_max_acc_rad_s2[i] * vel_scale;
                        slew_axis(&st[i], st[i].goal_pos, eff_vel * cpr_rad, eff_acc * cpr_rad, dt);
                    }

                    /* Following-error watchdog */
                    double ferr_rad = fabs(counts_to_rad(i, st[i].cmd_pos - (double)st[i].actual_pos));
                    double vel_rad = fabs(counts_to_rad(i, st[i].cmd_vel));
                    if (ferr_rad > (FERR_STATIC_RAD + FERR_LAG_S * vel_rad)) {
                        if (++st[i].ferr_over_ticks >= ferr_trip_ticks) {
                            ferr_mask |= (1U << i);
                            fprintf(stderr, "[robot-revpi] FERR TRIP on J%d: %.4f rad\n", i + 1, ferr_rad);
                        }
                    } else {
                        st[i].ferr_over_ticks = 0;
                    }
                }
                /* 1 kHz per-axis hard torque ceiling watchdog (CiA-402 0x6077 permille) */
                if (torque_watchdog_step(
                        i, st[i].actual_torque, max_trq[i], torque_trip_ticks,
                        &st[i].torque_over_ticks, &torque_fault_mask,
                        &torque_trip_axis, &torque_trip_permille)) {
                    fprintf(stderr, "[robot-revpi] TORQUE TRIP on J%d: %d permille (limit %d, %d ticks)\n",
                            i + 1, (int)st[i].actual_torque, max_trq[i], torque_trip_ticks);
                }
            } else {
                st[i].op_latched = false;
                st[i].torque_over_ticks = 0;
            }
            cw_out[i] = cw;
            mode_out[i] = mode;
        }

        if (ferr_mask != 0 || torque_fault_mask != 0 || drive_fault_mask != 0) {
            all_op = false;
            for (int i = 0; i < g_num_axes; i++) {
                cw_out[i] = 0x0000;
                st[i].cmd_pos = (double)st[i].actual_pos;
                st[i].goal_pos = st[i].cmd_pos;
                st[i].hold_at_enable_pos = st[i].cmd_pos;
                st[i].cmd_vel = 0.0;
                st[i].hm35_state = 0;
                st[i].op_latched = false;
                st[i].fault_reset_ticks = 0;
            }
        }
        for (int i = 0; i < g_num_axes; i++) {
            EC_WRITE_S8 (pd + off[i].off_mode_op,    mode_out[i]);
            EC_WRITE_U16(pd + off[i].off_ctrlword,   cw_out[i]);
            EC_WRITE_S32(pd + off[i].off_target_pos, (int32_t)llround(st[i].cmd_pos));
        }

        ecrt_master_application_time(master, real_ns());
        if ((cycle & 1) == 0) ecrt_master_sync_reference_clock(master);
        ecrt_master_sync_slave_clocks(master);
        ecrt_domain_queue(domain);
        ecrt_master_send(master);

        if ((cycle & 3) == 0 || ferr_mask != 0 || torque_fault_mask != 0 || drive_fault_mask != 0) {
            unsigned int pub_hm35 = hm35_done;
            if (!any_hm35 && pub_hm35 == 0 && ds.wc_state == EC_WC_COMPLETE) {
                for (int i = 0; i < g_num_axes; i++)
                    if (st[i].statusword & 0x8000U) pub_hm35 |= (1U << i);
            }
            pthread_mutex_lock(&g_sh.lock);
            memcpy(g_sh.snap, st, sizeof(st));
            for (int i = 0; i < g_num_axes; i++) {
                g_sh.hold_at_enable[i] = counts_to_rad(i, st[i].hold_at_enable_pos);
            }
            if (drive_fault_mask != 0) {
                g_sh.enable_req = false;
                for (int i = 0; i < MAX_AXES; i++) g_sh.goal_valid[i] = false;
            }
            g_sh.cycles = cycle;
            g_sh.wkc = ds.working_counter;
            g_sh.wc_state = (unsigned int)ds.wc_state;
            g_sh.slaves_responding = ms.slaves_responding;
            g_sh.al_states = ms.al_states;
            g_sh.all_op_enabled = all_op;
            g_sh.fault_count = fault_count;
            g_sh.hm35_active = any_hm35;
            g_sh.hm35_done_mask = pub_hm35;
            g_sh.hm35_err_mask = hm35_err;
            g_sh.ferr_trip_mask = ferr_mask;
            g_sh.torque_fault_mask = torque_fault_mask;
            g_sh.drive_fault_mask = drive_fault_mask;
            g_sh.torque_trip_axis = torque_trip_axis;
            g_sh.torque_trip_permille = torque_trip_permille;
            pthread_mutex_unlock(&g_sh.lock);
        }
    }

    fprintf(stderr, "[robot-revpi] shutting down, disabling all %d axes...\n", g_num_axes);
    for (int k = 0; k < 25; k++) {
        ecrt_master_receive(master);
        ecrt_domain_process(domain);
        for (int i = 0; i < g_num_axes; i++) EC_WRITE_U16(pd + off[i].off_ctrlword, 0x0006);
        ecrt_domain_queue(domain);
        ecrt_master_send(master);
        usleep(4000);
    }
    pthread_join(htid, NULL);
    ecrt_release_master(master);
    return 0;
}

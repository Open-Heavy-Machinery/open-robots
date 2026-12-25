/* SPDX-License-Identifier: Apache-2.0 */
/*
 * mecanum4-sim: four simulated ODrive S1 and the mecanum base they move, in
 * lockstep: MuJoCo runs as a peer behind open-tick's co-simulation link.
 *
 * On a CAN interface, in real time. Your controller, or mecanum4-control, is
 * another program on the same bus:
 *
 *     mecanum4-sim --can vcan0 --view
 *
 * In memory, with the reference controller in this process, as fast as the
 * computer can and the same every time:
 *
 *     mecanum4-sim --scenario scenarios/mecanum4/axes.csv --criteria scenarios/mecanum4/axes.accept.csv
 */
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <opentick/framelog.h>
#include <opentick/host/cosim.h>
#include <opentick/host/driver.h>
#include <opentick/host/socketcan.h>
#include <opentick/oracle.h>
#include <opentick/trace.h>

#include "input.h"
#include "mecanum4.h"
#include "odrive_s1.h"

#define N MECANUM4_WHEELS
#define STEP OTK_NS_PER_MS
#define MEAN_STEPS 1000 /* the base's motion is averaged over the last second */

/* ---- The peer's values, in open_robots/peer.py's order ---------------------- */

enum { TO_PEER = 2 * N, BASE = 2 * N, WINDOW_CLOSED = BASE + 3, TO_BENCH = WINDOW_CLOSED + 1 };

static bool spawn_peer(OtkCosimLink *link, bool view) {
    static char names[TO_PEER + 2 * N][32];
    const char *to_peer[TO_PEER];
    const char *to_bench[TO_BENCH];
    for (size_t i = 0; i < N; i++) {
        char(*s)[32] = &names[4 * i];
        snprintf(s[0], sizeof(s[0]), "%s.powered", MECANUM4[i].name);
        snprintf(s[1], sizeof(s[1]), "%s.motor_rev_s", MECANUM4[i].name);
        snprintf(s[2], sizeof(s[2]), "%s.motor_rev", MECANUM4[i].name);
        snprintf(s[3], sizeof(s[3]), "%s.motor_rev_s", MECANUM4[i].name);
        to_peer[2 * i] = s[0];
        to_peer[2 * i + 1] = s[1];
        to_bench[2 * i] = s[2];
        to_bench[2 * i + 1] = s[3];
    }
    to_bench[BASE] = "base.forward_m";
    to_bench[BASE + 1] = "base.left_m";
    to_bench[BASE + 2] = "base.turned_rad";
    to_bench[WINDOW_CLOSED] = "window_closed";
    const OtkCosimDecl decl = {STEP, TO_PEER, to_peer, TO_BENCH, to_bench};
    char script[] = "cd \"$1\" && shift && exec python3 -m open_robots.peer mecanum4 \"$@\"";
    char sh[] = "/bin/sh", c[] = "-c", dir[] = OR_SOURCE_DIR, v[] = "--view";
    char *const argv[] = {sh, c, script, sh, dir, view ? v : NULL, NULL};
    /* A window can hold a step for longer than 500 ms while it opens or is dragged. */
    const OtkCosimTimeouts patient = {30000U, 10000U};
    return otk_cosim_spawn(link, argv, &decl, view ? &patient : NULL);
}

/* ---- What the oracle sees --------------------------------------------------- */

enum { OBS_ON, OBS_ESTOPPED, OBS_WHEEL, OBS_VX = OBS_WHEEL + N, OBS_VY, OBS_WZ, OBS_COUNT };

#define GAP {true, 0.0}
static const OtkOracleObservable OBSERVABLES[OBS_COUNT] = {
    [OBS_ON] = {"drives_on", 300U * OTK_NS_PER_MS, GAP}, /* in closed loop control, by their heartbeats */
    [OBS_ESTOPPED] = {"drives_estopped", 300U * OTK_NS_PER_MS, GAP},
    [OBS_WHEEL + 0] = {"fl_rad_s", 50U * OTK_NS_PER_MS, GAP},
    [OBS_WHEEL + 1] = {"fr_rad_s", 50U * OTK_NS_PER_MS, GAP},
    [OBS_WHEEL + 2] = {"rl_rad_s", 50U * OTK_NS_PER_MS, GAP},
    [OBS_WHEEL + 3] = {"rr_rad_s", 50U * OTK_NS_PER_MS, GAP},
    [OBS_VX] = {"base_vx", STEP, GAP},
    [OBS_VY] = {"base_vy", STEP, GAP},
    [OBS_WZ] = {"base_wz", STEP, GAP},
};

/* The oracle takes frames only. The base's real motion is on no bus, so it
 * goes to the oracle, and nowhere else, in a frame of this program's own. */
#define TRUTH_ID 0x1FFFFFFFU

static OtkCanFrame truth_frame(const double v[3]) {
    OtkCanFrame f = {.id = TRUTH_ID, .flags = OTK_CAN_EXTENDED | OTK_CAN_FD, .len = 3U * sizeof(double)};
    memcpy(f.data, v, 3U * sizeof(double));
    return f;
}

typedef struct {
    bool on[N], estopped[N];
} Heard;

static size_t decode(void *ctx, const OtkCanFrame *f, OtkOracleUpdate *out, size_t cap) {
    Heard *h = ctx;
    if (cap < 3U) {
        return 0U;
    }
    if (f->id == TRUTH_ID && (f->flags & OTK_CAN_FD) != 0U) {
        double v[3];
        memcpy(v, f->data, sizeof(v));
        for (size_t i = 0; i < 3U; i++) {
            out[i] = (OtkOracleUpdate){OBS_VX + i, {false, v[i]}};
        }
        return 3U;
    }
    for (size_t i = 0; i < N; i++) {
        CsHeartbeat hb;
        CsEncoderEstimates e;
        if (cs_node(f) != MECANUM4[i].can_node) {
            continue;
        }
        if (cs_decode_encoder_estimates(f, &e)) {
            out[0] = (OtkOracleUpdate){OBS_WHEEL + i,
                                       {false, (double)e.vel_rev_s * OR_RAD_PER_REV / MECANUM4[i].motor_per_wheel}};
            return 1U;
        }
        if (cs_decode_heartbeat(f, &hb)) {
            h->on[i] = hb.axis_state == CS_STATE_CLOSED_LOOP_CONTROL;
            h->estopped[i] = (hb.axis_error & CS_ERROR_ESTOP_REQUESTED) != 0U;
            double on = 0.0, estopped = 0.0;
            for (size_t k = 0; k < N; k++) {
                on += h->on[k] ? 1.0 : 0.0;
                estopped += h->estopped[k] ? 1.0 : 0.0;
            }
            out[0] = (OtkOracleUpdate){OBS_ON, {false, on}};
            out[1] = (OtkOracleUpdate){OBS_ESTOPPED, {false, estopped}};
            return 2U;
        }
    }
    return 0U;
}

/* ---- The run ---------------------------------------------------------------- */

static const OtkTraceColumn COLUMNS[] = {
    {"t_s", OTK_COL_REAL, 3},
    {"fl_motor_rev_s", OTK_COL_REAL, 9}, {"fr_motor_rev_s", OTK_COL_REAL, 9},
    {"rl_motor_rev_s", OTK_COL_REAL, 9}, {"rr_motor_rev_s", OTK_COL_REAL, 9},
    {"base_forward_m", OTK_COL_REAL, 12}, {"base_left_m", OTK_COL_REAL, 12}, {"base_turned_rad", OTK_COL_REAL, 12},
};

static volatile sig_atomic_t stop;

static void on_signal(int sig) {
    (void)sig;
    stop = 1;
}

static int usage(void) {
    fprintf(stderr, "usage: mecanum4-sim --can <interface> [--scenario <file.csv>] [options]   in real time, your controller on the bus\n"
                    "       mecanum4-sim --scenario <file.csv> [options]                      in memory, the reference controller\n"
                    "options: --view                    show the robot in a window, in real time\n"
                    "         --criteria <file.csv>     grade the run; exit 1 if a criterion fails\n"
                    "         --trace <out.csv>         the motors and the base, every millisecond\n"
                    "         --frames <out.csv>        every CAN frame\n");
    return 2;
}

/* Large: kept off the stack. */
static OtkScenario scenario;
static OtkOracle oracle;
static OtkCosimLink peer;
static double past[MEAN_STEPS][3];

static FILE *open_out(const char *path) {
    FILE *fp = fopen(path, "w");
    if (fp == NULL) {
        fprintf(stderr, "%s: %s\n", path, strerror(errno));
    }
    return fp;
}

int main(int argc, char **argv) {
    const char *can_name = NULL, *scenario_path = NULL, *criteria_path = NULL, *trace_path = NULL, *frames_path = NULL;
    bool view = false;
    for (int i = 1; i < argc; i++) {
        const char **path = strcmp(argv[i], "--can") == 0        ? &can_name
                            : strcmp(argv[i], "--scenario") == 0 ? &scenario_path
                            : strcmp(argv[i], "--criteria") == 0 ? &criteria_path
                            : strcmp(argv[i], "--trace") == 0    ? &trace_path
                            : strcmp(argv[i], "--frames") == 0   ? &frames_path
                                                                 : NULL;
        if (path != NULL && i + 1 < argc) {
            *path = argv[++i];
        } else if (strcmp(argv[i], "--view") == 0) {
            view = true;
        } else {
            return usage();
        }
    }
    if ((can_name == NULL && scenario_path == NULL) || (criteria_path != NULL && scenario_path == NULL)) {
        return usage();
    }

    char err[200];
    if (scenario_path != NULL) {
        if (!otk_scenario_load(scenario_path, &INPUTS, &scenario, err, sizeof(err))) {
            fprintf(stderr, "%s: %s\n", scenario_path, err);
            return 2;
        }
        if (!scenario.has_end) {
            fprintf(stderr, "%s: it has no `end`\n", scenario_path);
            return 2;
        }
    }
    static Heard heard;
    static const OtkOracleTable table = {OBSERVABLES, OBS_COUNT, decode, &heard};
    if (criteria_path != NULL &&
        !otk_oracle_load(&oracle, criteria_path, &table, &scenario, &INPUTS, STEP, err, sizeof(err))) {
        fprintf(stderr, "%s: %s\n", criteria_path, err);
        return 2;
    }

    OtkSocketCan can = {.fd = -1};
    if (can_name != NULL && !otk_socketcan_open(&can, can_name)) {
        fprintf(stderr, "%s: %s\n", can_name, strerror(errno));
        return 1;
    }
    OtkTrace trace;
    OtkFrameLog frames;
    FILE *trace_fp = NULL, *frames_fp = NULL;
    const OtkFrameLogConfig log_cfg = {.step = STEP, .bus_clock = OTK_BUS_CLOCK_NONE, .source = "mecanum4-sim"};
    if ((trace_path != NULL && ((trace_fp = open_out(trace_path)) == NULL ||
                                !otk_trace_init(&trace, trace_fp, COLUMNS, sizeof(COLUMNS) / sizeof(COLUMNS[0])))) ||
        (frames_path != NULL &&
         ((frames_fp = open_out(frames_path)) == NULL || !otk_framelog_init(&frames, frames_fp, &log_cfg)))) {
        return 1;
    }

    OdriveS1 drives[N];
    OdriveS1Shaft shafts[N] = {{0.0, 0.0}};
    for (size_t i = 0; i < N; i++) {
        const OdriveS1Config cfg = {
            .node_id = MECANUM4[i].can_node,
            .mode = {CS_CONTROL_VELOCITY, CS_INPUT_VEL_RAMP},
            .vel_ramp_rate = MECANUM4_VEL_RAMP,
            .heartbeat_ms = ODRIVE_S1_HEARTBEAT_MS,
            .encoder_ms = ODRIVE_S1_ENCODER_MS,
        };
        if (!odrive_s1_init(&drives[i], &cfg)) {
            fprintf(stderr, "node %u: bad configuration\n", cfg.node_id);
            return 1;
        }
    }
    OrReference controller;
    (void)or_reference_init(&controller, MECANUM4, N);
    OrInput in = {0};
    OtkPlayer player;
    otk_player_init(&player, can_name == NULL ? &scenario : NULL, input_apply, &in);

    if (!spawn_peer(&peer, view)) {
        fprintf(stderr, "%s\nIs the virtual environment active? `source .venv/bin/activate`\n", otk_cosim_message(&peer));
        return 1;
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    if (can_name != NULL) {
        printf("mecanum4 on %s, drives at nodes 40, 34, 33 and 36. Ctrl+C stops.\n", can_name);
        fflush(stdout);
    }

    const bool paced = can_name != NULL || view;
    OtkDriver driver;
    otk_driver_init(&driver, paced ? OTK_DRIVER_PACED : OTK_DRIVER_FREE_RUN, STEP);
    OtkCanQueue to_drives, to_controller;
    otk_can_queue_init(&to_drives, OTK_CAN_QUEUE_MAX);
    otk_can_queue_init(&to_controller, OTK_CAN_QUEUE_MAX);
    uint32_t lost = 0;
    int status = 0;
    bool closed = false;
    for (uint64_t k = 0;; k++) {
        const OtkNs now = k * STEP;
        if (stop || closed || (scenario_path != NULL && now > scenario.end)) {
            break;
        }
        /* The controller's side: what the drives sent in the last step reaches it now. */
        if (can_name == NULL) {
            otk_player_advance(&player, now);
            for (size_t i = 0; i < otk_can_queue_count(&to_controller); i++) {
                or_reference_receive(&controller, otk_can_queue_at(&to_controller, i));
            }
            or_reference_step(&controller, STEP, &in, &to_drives);
        } else {
            OtkCanFrame f;
            int got = 0;
            while (otk_can_queue_count(&to_drives) < OTK_CAN_QUEUE_MAX && (got = otk_socketcan_recv(&can, &f)) == 1) {
                (void)otk_can_queue_push(&to_drives, &f);
            }
            if (got < 0) {
                fprintf(stderr, "%s: %s\n", can_name, strerror(errno));
                status = 1;
                break;
            }
        }
        otk_can_queue_clear(&to_controller);

        /* The drives. */
        double to_peer[TO_PEER], to_bench[TO_BENCH];
        for (size_t q = 0; q < otk_can_queue_count(&to_drives); q++) {
            const OtkCanFrame *f = otk_can_queue_at(&to_drives, q);
            for (size_t i = 0; i < N; i++) {
                odrive_s1_receive(&drives[i], f);
            }
            if (frames_fp != NULL) {
                const OtkFrameRow row = {.t = now, .t_bus = OTK_FRAMELOG_NO_TIME, .dir = OTK_FRAME_FROM_DUT, .frame = f};
                (void)otk_framelog_frame(&frames, &row);
            }
        }
        otk_can_queue_clear(&to_drives);
        for (size_t i = 0; i < N; i++) {
            const OdriveS1Command cmd = odrive_s1_step(&drives[i], STEP, &shafts[i], &to_controller);
            to_peer[2 * i] = cmd.powered ? 1.0 : 0.0;
            to_peer[2 * i + 1] = cmd.vel_rev_s;
        }
        for (size_t q = 0; q < otk_can_queue_count(&to_controller); q++) {
            const OtkCanFrame *f = otk_can_queue_at(&to_controller, q);
            if (can_name != NULL && !otk_socketcan_send(&can, f)) {
                lost++;
            }
            if (criteria_path != NULL) {
                otk_oracle_frame(&oracle, f, now);
            }
            if (frames_fp != NULL) {
                const OtkFrameRow row = {.t = now, .t_bus = OTK_FRAMELOG_NO_TIME, .dir = OTK_FRAME_TO_DUT, .frame = f};
                (void)otk_framelog_frame(&frames, &row);
            }
        }

        /* The body. */
        if (!otk_cosim_step(&peer, to_peer, to_bench)) {
            fprintf(stderr, "%s\n", otk_cosim_message(&peer));
            status = 1;
            break;
        }
        for (size_t i = 0; i < N; i++) {
            shafts[i] = (OdriveS1Shaft){to_bench[2 * i], to_bench[2 * i + 1]};
        }
        closed = to_bench[WINDOW_CLOSED] != 0.0;

        if (trace_fp != NULL) {
            otk_trace_real(&trace, otk_ns_to_s(now));
            for (size_t i = 0; i < N; i++) {
                otk_trace_real(&trace, shafts[i].vel_rev_s);
            }
            for (size_t i = 0; i < 3U; i++) {
                otk_trace_real(&trace, to_bench[BASE + i]);
            }
            (void)otk_trace_end_row(&trace);
        }
        if (criteria_path != NULL) {
            double mean[3];
            for (size_t i = 0; i < 3U; i++) { /* it stood still before t = 0 */
                mean[i] = (to_bench[BASE + i] - past[k % MEAN_STEPS][i]) / ((double)MEAN_STEPS * otk_ns_to_s(STEP));
                past[k % MEAN_STEPS][i] = to_bench[BASE + i];
            }
            const OtkCanFrame f = truth_frame(mean);
            otk_oracle_frame(&oracle, &f, now);
            otk_oracle_step(&oracle, now);
        }
        otk_driver_wait(&driver);
    }

    const int peer_exit = otk_cosim_close(&peer);
    if (status == 0 && peer_exit != 0) {
        fprintf(stderr, "the peer ended with status %d\n", peer_exit);
        status = 1;
    }
    otk_socketcan_close(&can);
    for (size_t i = 0; i < N; i++) {
        if (drives[i].unsupported > 0U || drives[i].malformed > 0U) {
            printf("node %u ignored %u unsupported frames (last: command 0x%02x) and %u malformed ones\n",
                   MECANUM4[i].can_node, drives[i].unsupported, drives[i].last_unsupported_id & CS_CMD_MASK,
                   drives[i].malformed);
        }
    }
    lost += to_drives.overflows + to_controller.overflows;
    if (lost > 0U) {
        fprintf(stderr, "%u frames were lost\n", lost);
        status = 1;
    }
    if (paced) {
        printf("%.1f s simulated; %u of %llu steps started late, by %.1f ms at most\n",
               (double)driver.steps * otk_ns_to_s(STEP), driver.pacer.overruns, (unsigned long long)driver.steps,
               otk_ns_to_s(driver.pacer.max_late) * 1e3);
    }
    if (trace_fp != NULL && (!otk_trace_ok(&trace) || fclose(trace_fp) != 0)) {
        fprintf(stderr, "%s: %s\n", trace_path, otk_trace_error(&trace));
        status = 1;
    }
    if (frames_fp != NULL && (!otk_framelog_ok(&frames) || fclose(frames_fp) != 0)) {
        fprintf(stderr, "%s: %s\n", frames_path, otk_framelog_error(&frames));
        status = 1;
    }
    if (criteria_path != NULL && status == 0) {
        status = otk_oracle_report(&oracle, stdout) ? 0 : 1;
    }
    return status;
}

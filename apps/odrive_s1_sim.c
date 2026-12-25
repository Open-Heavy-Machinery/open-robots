/* SPDX-License-Identifier: Apache-2.0 */
/*
 * odrive-s1-sim: simulated ODrive S1 drives on a CAN interface, in real time.
 *
 *     odrive-s1-sim vcan0 --node 40 --node 34 --node 33 --node 36
 *
 * Each drive turns an ideal shaft with no load: it holds the commanded speed
 * exactly, and slows down by itself when the drive lets go.
 */
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <opentick/host/driver.h>
#include <opentick/host/socketcan.h>

#include "odrive_s1.h"

#define MAX_NODES 16
#define COAST_S 0.5 /* time constant of a free shaft: an estimate, only so that it stops */

static const OtkNs STEP = OTK_NS_PER_MS;
static volatile sig_atomic_t stop;

static void on_signal(int sig) {
    (void)sig;
    stop = 1;
}

static int usage(void) {
    fprintf(stderr, "usage: odrive-s1-sim <interface> --node <0..62> [--node ...] [--ramp <rev/s^2>] [--seconds <s>]\n");
    return 2;
}

static bool number(const char *text, double lo, double hi, double *out) {
    char *end;
    const double v = strtod(text, &end);
    if (end == text || *end != '\0' || !(v >= lo && v <= hi)) {
        return false;
    }
    *out = v;
    return true;
}

int main(int argc, char **argv) {
    OdriveS1 drives[MAX_NODES];
    OdriveS1Shaft shafts[MAX_NODES] = {{0.0, 0.0}};
    int nodes[MAX_NODES];
    int n = 0;
    double ramp = 10.0; /* rev/s^2: a choice of this program, not a default of ODrive's */
    double seconds = 0.0;

    if (argc < 2 || argv[1][0] == '-') {
        return usage();
    }
    for (int i = 2; i < argc; i += 2) {
        double v;
        if (i + 1 >= argc) {
            return usage();
        }
        if (strcmp(argv[i], "--node") == 0 && n < MAX_NODES && number(argv[i + 1], 0, 62, &v) && v == floor(v)) {
            nodes[n] = (int)v;
            for (int k = 0; k < n; k++) {
                if (nodes[k] == nodes[n]) {
                    fprintf(stderr, "node %d is given twice\n", nodes[n]);
                    return 2;
                }
            }
            n++;
        } else if (strcmp(argv[i], "--ramp") == 0 && number(argv[i + 1], 1e-3, 1e6, &ramp)) {
        } else if (strcmp(argv[i], "--seconds") == 0 && number(argv[i + 1], 1e-3, 1e6, &seconds)) {
        } else {
            return usage();
        }
    }
    if (n == 0) {
        return usage();
    }
    for (int i = 0; i < n; i++) {
        const OdriveS1Config cfg = {
            .node_id = (uint8_t)nodes[i],
            .mode = {CS_CONTROL_VELOCITY, CS_INPUT_VEL_RAMP},
            .vel_ramp_rate = ramp,
            .heartbeat_ms = ODRIVE_S1_HEARTBEAT_MS,
            .encoder_ms = ODRIVE_S1_ENCODER_MS,
        };
        if (!odrive_s1_init(&drives[i], &cfg)) {
            return usage();
        }
    }

    OtkSocketCan can;
    if (!otk_socketcan_open(&can, argv[1])) {
        fprintf(stderr, "%s: %s\n", argv[1], strerror(errno));
        return 1;
    }
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    printf("%d ODrive S1 on %s, ramp %g rev/s^2. Ctrl+C stops.\n", n, argv[1], ramp);
    fflush(stdout);

    OtkDriver driver;
    otk_driver_init(&driver, OTK_DRIVER_PACED, STEP);
    OtkCanQueue tx;
    otk_can_queue_init(&tx, OTK_CAN_QUEUE_MAX);
    uint32_t unsent = 0;
    int status = 0;
    const double dt = otk_ns_to_s(STEP);
    while (!stop && (seconds <= 0.0 || (double)driver.steps * dt < seconds)) {
        OtkCanFrame f;
        int got;
        while ((got = otk_socketcan_recv(&can, &f)) == 1) {
            for (int i = 0; i < n; i++) {
                odrive_s1_receive(&drives[i], &f);
            }
        }
        if (got < 0) {
            fprintf(stderr, "%s: %s\n", argv[1], strerror(errno));
            status = 1;
            break;
        }
        for (int i = 0; i < n; i++) {
            const OdriveS1Command cmd = odrive_s1_step(&drives[i], STEP, &shafts[i], &tx);
            shafts[i].vel_rev_s = cmd.powered ? cmd.vel_rev_s : shafts[i].vel_rev_s * (1.0 - dt / COAST_S);
            shafts[i].pos_rev += shafts[i].vel_rev_s * dt;
        }
        for (size_t i = 0; i < otk_can_queue_count(&tx); i++) {
            unsent += otk_socketcan_send(&can, otk_can_queue_at(&tx, i)) ? 0U : 1U;
        }
        otk_can_queue_clear(&tx);
        otk_driver_wait(&driver);
    }
    otk_socketcan_close(&can);

    for (int i = 0; i < n; i++) {
        const OdriveS1 *d = &drives[i];
        printf("node %d: %s, %.3f rev/s, %u frames accepted, %u unsupported, %u malformed", nodes[i],
               d->state == CS_STATE_IDLE ? "idle" : "closed loop", shafts[i].vel_rev_s, d->accepted, d->unsupported,
               d->malformed);
        if (d->unsupported > 0U) {
            printf(" (last unsupported: command 0x%02x)", d->last_unsupported_id & CS_CMD_MASK);
        }
        printf("\n");
    }
    if (unsent > 0U || tx.overflows > 0U) {
        printf("%u frames were not sent\n", unsent + tx.overflows);
    }
    return status;
}

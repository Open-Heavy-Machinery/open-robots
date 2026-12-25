/* SPDX-License-Identifier: Apache-2.0 */
/*
 * mecanum4-control: the reference controller on a CAN interface. It sees the
 * robot only through the bus, as yours would.
 *
 *     mecanum4-control vcan0 --vy 0.3
 *     mecanum4-control vcan0 --scenario scenarios/mecanum4/axes.csv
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

#include "input.h"
#include "mecanum4.h"

static volatile sig_atomic_t stop;

static void on_signal(int sig) {
    (void)sig;
    stop = 1;
}

static int usage(void) {
    fprintf(stderr, "usage: mecanum4-control <interface> [--vx <m/s>] [--vy <m/s>] [--wz <rad/s>]\n"
                    "       mecanum4-control <interface> --scenario <file.csv>\n");
    return 2;
}

static OtkScenario scenario;

int main(int argc, char **argv) {
    static const char *const STATES[] = {"off", "arming the drives", "running", "stopped"};
    OrInput in = {.enable = true};
    const char *file = NULL;
    if (argc < 2 || argv[1][0] == '-') {
        return usage();
    }
    for (int i = 2; i < argc; i += 2) {
        if (i + 1 >= argc) {
            return usage();
        }
        char *end;
        const double v = strtod(argv[i + 1], &end);
        const bool number = end != argv[i + 1] && *end == '\0' && isfinite(v);
        if (strcmp(argv[i], "--scenario") == 0) {
            file = argv[i + 1];
        } else if (strcmp(argv[i], "--vx") == 0 && number) {
            in.twist.vx_m_s = v;
        } else if (strcmp(argv[i], "--vy") == 0 && number) {
            in.twist.vy_m_s = v;
        } else if (strcmp(argv[i], "--wz") == 0 && number) {
            in.twist.wz_rad_s = v;
        } else {
            return usage();
        }
    }
    OtkPlayer player;
    if (file != NULL) {
        char err[160];
        if (!otk_scenario_load(file, &INPUTS, &scenario, err, sizeof(err))) {
            fprintf(stderr, "%s: %s\n", file, err);
            return 2;
        }
        in = (OrInput){0};
    }
    otk_player_init(&player, file != NULL ? &scenario : NULL, input_apply, &in);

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

    OrReference controller;
    (void)or_reference_init(&controller, MECANUM4, MECANUM4_WHEELS);
    OtkCanQueue tx;
    otk_can_queue_init(&tx, OTK_CAN_QUEUE_MAX);
    OtkDriver driver;
    otk_driver_init(&driver, OTK_DRIVER_PACED, OTK_NS_PER_MS);
    OrState shown = OR_OFF;
    uint32_t unsent = 0;
    int status = 0;
    printf("waiting for the drives on %s. Ctrl+C stops the robot.\n", argv[1]);
    fflush(stdout);
    /* The scenario's time starts with the first frame on the bus: the robot is there. */
    bool heard = false;
    OtkNs now = 0;
    while (true) {
        OtkCanFrame f;
        int got;
        while ((got = otk_socketcan_recv(&can, &f)) == 1) {
            heard = true;
            or_reference_receive(&controller, &f);
        }
        if (got < 0) {
            fprintf(stderr, "%s: %s\n", argv[1], strerror(errno));
            status = 1;
            break;
        }
        const bool last = stop || otk_player_done(&player, now);
        if (last) {
            in.enable = false;
            in.estop = false;
        } else if (heard) {
            otk_player_advance(&player, now);
        }
        if (heard) {
            or_reference_step(&controller, OTK_NS_PER_MS, &in, &tx);
            now += OTK_NS_PER_MS;
        }
        for (size_t i = 0; i < otk_can_queue_count(&tx); i++) {
            unsent += otk_socketcan_send(&can, otk_can_queue_at(&tx, i)) ? 0U : 1U;
        }
        otk_can_queue_clear(&tx);
        if (controller.state != shown) {
            shown = controller.state;
            printf("%s\n", STATES[shown]);
            fflush(stdout);
        }
        if (last) {
            break;
        }
        otk_driver_wait(&driver);
    }
    otk_socketcan_close(&can);
    if (unsent > 0U || tx.overflows > 0U) {
        fprintf(stderr, "%u frames were not sent\n", unsent + tx.overflows);
        status = 1;
    }
    return status;
}

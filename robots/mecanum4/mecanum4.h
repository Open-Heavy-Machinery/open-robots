/* SPDX-License-Identifier: Apache-2.0 */
/* Written by open_robots/model.py from robots/mecanum4/profile.json. Do not edit. */
#ifndef OPEN_ROBOTS_MECANUM4_H
#define OPEN_ROBOTS_MECANUM4_H

#include "wheel.h"

#define MECANUM4_WHEELS 4
#define MECANUM4_VEL_RAMP 40.0 /* rev/s^2 of the motor */

/* name, x and y in m, heading and roller in rad, radius in m, motor turns per wheel turn, CAN node */
static const OrWheel MECANUM4[MECANUM4_WHEELS] = {
    {"fl", 0.195, 0.195, 0.0, -0.7853981633974483, 0.0762, -9.0, 40},
    {"fr", 0.195, -0.195, 0.0, 0.7853981633974483, 0.0762, 9.0, 34},
    {"rl", -0.195, 0.195, 0.0, 0.7853981633974483, 0.0762, -9.0, 33},
    {"rr", -0.195, -0.195, 0.0, -0.7853981633974483, 0.0762, 9.0, 36},
};

#endif

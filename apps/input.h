/* SPDX-License-Identifier: Apache-2.0 */
/* What a scenario can ask of the reference controller, for the programs that play one. */
#ifndef OPEN_ROBOTS_INPUT_H
#define OPEN_ROBOTS_INPUT_H

#include <opentick/player.h>
#include <opentick/signals.h>

#include "reference.h"

enum { IN_ENABLE, IN_ESTOP, IN_VX, IN_VY, IN_WZ, IN_COUNT };

static const char *const INPUT_NAMES[IN_COUNT] = {
    [IN_ENABLE] = "enable", [IN_ESTOP] = "estop", [IN_VX] = "vx_m_s", [IN_VY] = "vy_m_s", [IN_WZ] = "wz_rad_s",
};
static const OtkSignalTable INPUTS = {INPUT_NAMES, IN_COUNT};

static inline void input_apply(void *ctx, OtkSignalId signal, double value) {
    OrInput *in = ctx;
    switch (signal) {
    case IN_ENABLE: in->enable = value != 0.0; break;
    case IN_ESTOP: in->estop = value != 0.0; break;
    case IN_VX: in->twist.vx_m_s = value; break;
    case IN_VY: in->twist.vy_m_s = value; break;
    case IN_WZ: in->twist.wz_rad_s = value; break;
    default: break;
    }
}

#endif /* OPEN_ROBOTS_INPUT_H */

/* SPDX-License-Identifier: Apache-2.0 */
#include "reference.h"

#include <string.h>

#include "can_simple.h"

static void put(OtkCanQueue *tx, OtkCanFrame f) {
    (void)otk_can_queue_push(tx, &f); /* the queue counts what it loses */
}

bool or_reference_init(OrReference *c, const OrWheel *wheels, size_t n) {
    if (n == 0U || n > OR_MAX_WHEELS) {
        return false;
    }
    memset(c, 0, sizeof(*c));
    c->wheels = wheels;
    c->n = n;
    return true;
}

void or_reference_receive(OrReference *c, const OtkCanFrame *f) {
    CsHeartbeat m;
    if (!cs_decode_heartbeat(f, &m)) {
        return;
    }
    for (size_t i = 0; i < c->n; i++) {
        if (cs_node(f) == c->wheels[i].can_node) {
            c->closed_loop[i] = m.axis_state == CS_STATE_CLOSED_LOOP_CONTROL;
            c->let_go = c->let_go || (c->state == OR_RUNNING && !c->closed_loop[i]);
        }
    }
}

static void all_idle(const OrReference *c, OtkCanQueue *tx) {
    for (size_t i = 0; i < c->n; i++) {
        put(tx, cs_encode_set_axis_state(c->wheels[i].can_node, CS_STATE_IDLE));
    }
}

static void arm(OrReference *c, OtkCanQueue *tx) {
    bool ready = true;
    for (size_t i = 0; i < c->n; i++) {
        ready = ready && c->closed_loop[i];
    }
    if (ready) {
        c->state = OR_RUNNING;
        c->let_go = false;
        return;
    }
    if (c->now < c->next_arm) {
        return;
    }
    c->next_arm = c->now + OR_ARM_NS;
    for (size_t i = 0; i < c->n; i++) {
        if (!c->closed_loop[i]) {
            const uint8_t node = c->wheels[i].can_node;
            put(tx, cs_encode_clear_errors(node));
            put(tx, cs_encode_set_controller_mode(node, &(CsControllerMode){CS_CONTROL_VELOCITY, CS_INPUT_VEL_RAMP}));
            put(tx, cs_encode_set_input_vel(node, &(CsInputVel){0.0f, 0.0f})); /* a drive keeps the last speed it was told */
            put(tx, cs_encode_set_axis_state(node, CS_STATE_CLOSED_LOOP_CONTROL));
        }
    }
}

void or_reference_step(OrReference *c, OtkNs dt, const OrInput *in, OtkCanQueue *tx) {
    if (in->estop && c->state != OR_STOPPED) {
        put(tx, cs_encode_estop(CS_NODE_BROADCAST));
        c->state = OR_STOPPED;
    } else if (c->state == OR_RUNNING && c->let_go) {
        all_idle(c, tx); /* a base must not go on with the wheels it has left */
        c->state = OR_STOPPED;
    } else if (!in->enable && !in->estop && c->state != OR_OFF) {
        all_idle(c, tx);
        c->state = OR_OFF;
    } else if (in->enable && c->state == OR_OFF) {
        c->state = OR_ARMING;
        c->next_arm = c->now;
        memset(c->closed_loop, 0, sizeof(c->closed_loop)); /* only a heartbeat from now on counts */
    }
    if (c->state == OR_ARMING) {
        arm(c, tx);
    }
    if (c->state == OR_RUNNING && c->now >= c->next_command) {
        c->next_command = c->now + OR_COMMAND_NS;
        for (size_t i = 0; i < c->n; i++) {
            const CsInputVel m = {(float)or_motor_speed(&c->wheels[i], &in->twist), 0.0f};
            put(tx, cs_encode_set_input_vel(c->wheels[i].can_node, &m));
        }
    }
    c->now += dt;
}

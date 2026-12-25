/* SPDX-License-Identifier: Apache-2.0 */
#include "odrive_s1.h"

#include <math.h>
#include <string.h>

static bool mode_supported(const CsControllerMode *m) {
    return m->control_mode == CS_CONTROL_VELOCITY &&
           (m->input_mode == CS_INPUT_PASSTHROUGH || m->input_mode == CS_INPUT_VEL_RAMP);
}

static void unsupported(OdriveS1 *d, const OtkCanFrame *f) {
    d->unsupported++;
    d->last_unsupported_id = f->id;
}

bool odrive_s1_init(OdriveS1 *d, const OdriveS1Config *cfg) {
    if (cfg->node_id >= CS_NODE_BROADCAST || !isfinite(cfg->vel_ramp_rate) || cfg->vel_ramp_rate <= 0.0 ||
        !mode_supported(&cfg->mode)) {
        return false;
    }
    memset(d, 0, sizeof(*d));
    d->cfg = *cfg;
    d->mode = cfg->mode;
    d->state = CS_STATE_IDLE;
    d->next_heartbeat = otk_ns_from_ms(cfg->heartbeat_ms);
    d->next_encoder = otk_ns_from_ms(cfg->encoder_ms);
    return true;
}

static void set_state(OdriveS1 *d, const OtkCanFrame *f, uint32_t requested) {
    switch (requested) {
    case CS_STATE_UNDEFINED:
    case CS_STATE_IDLE:
        d->state = CS_STATE_IDLE;
        break;
    case CS_STATE_CLOSED_LOOP_CONTROL:
        if (d->state != CS_STATE_CLOSED_LOOP_CONTROL) {
            d->vel_setpoint = d->shaft_vel; /* the ramp starts from the shaft's own speed */
            d->state = CS_STATE_CLOSED_LOOP_CONTROL; /* a past disarm_reason does not prevent it */
            d->procedure_result = CS_RESULT_SUCCESS;
        }
        break;
    default: /* calibration, homing... */
        unsupported(d, f);
        return;
    }
    d->accepted++;
}

void odrive_s1_receive(OdriveS1 *d, const OtkCanFrame *f) {
    if ((f->flags & OTK_CAN_EXTENDED) != 0U || f->id > OTK_CAN_SFF_MASK ||
        (cs_node(f) != d->cfg.node_id && cs_node(f) != CS_NODE_BROADCAST)) {
        return;
    }
    switch (cs_cmd(f)) {
    case CS_CMD_ESTOP:
        if (d->state != CS_STATE_IDLE) {
            d->state = CS_STATE_IDLE;
            d->disarm_reason = CS_ERROR_ESTOP_REQUESTED;
            d->procedure_result = CS_RESULT_DISARMED;
        }
        d->accepted++;
        return;
    case CS_CMD_CLEAR_ERRORS:
        d->disarm_reason = 0U;
        d->procedure_result = CS_RESULT_SUCCESS;
        d->accepted++;
        return;
    case CS_CMD_SET_AXIS_STATE: {
        uint32_t requested;
        if (!cs_decode_set_axis_state(f, &requested)) {
            d->malformed++;
            return;
        }
        set_state(d, f, requested);
        return;
    }
    case CS_CMD_SET_CONTROLLER_MODE: {
        CsControllerMode m;
        if (!cs_decode_set_controller_mode(f, &m)) {
            d->malformed++;
            return;
        }
        if (!mode_supported(&m)) {
            unsupported(d, f); /* the mode it had stays */
            return;
        }
        d->mode = m;
        d->accepted++;
        return;
    }
    case CS_CMD_SET_INPUT_VEL: {
        CsInputVel m;
        if (!cs_decode_set_input_vel(f, &m) || !isfinite(m.vel_rev_s)) {
            d->malformed++;
            return;
        }
        d->input_vel = (double)m.vel_rev_s;
        d->accepted++;
        return;
    }
    case CS_CMD_HEARTBEAT:
    case CS_CMD_GET_ENCODER_ESTIMATES:
        if (f->len != 0U) { /* only the drive sends these with a payload: two nodes share an ID */
            d->malformed++;
            return;
        }
        if (cs_cmd(f) == CS_CMD_HEARTBEAT) {
            d->heartbeat_asked = true;
        } else {
            d->encoder_asked = true;
        }
        d->accepted++;
        return;
    default:
        unsupported(d, f);
        return;
    }
}

/* True once per period, and never for a period of 0. */
static bool due(OtkNs now, OtkNs *next, uint32_t period_ms) {
    if (period_ms == 0U || now < *next) {
        return false;
    }
    const OtkNs period = otk_ns_from_ms(period_ms);
    *next += ((now - *next) / period + 1U) * period; /* a step longer than the period sends once */
    return true;
}

OdriveS1Command odrive_s1_step(OdriveS1 *d, OtkNs dt, const OdriveS1Shaft *shaft, OtkCanQueue *tx) {
    d->now += dt;
    d->shaft_vel = shaft->vel_rev_s;

    OdriveS1Command cmd = {false, 0.0};
    if (d->state == CS_STATE_CLOSED_LOOP_CONTROL) {
        if (d->mode.input_mode == CS_INPUT_VEL_RAMP) {
            const double most = d->cfg.vel_ramp_rate * otk_ns_to_s(dt);
            const double left = d->input_vel - d->vel_setpoint;
            d->vel_setpoint = fabs(left) <= most ? d->input_vel : d->vel_setpoint + copysign(most, left);
        } else {
            d->vel_setpoint = d->input_vel;
        }
        cmd.powered = true;
        cmd.vel_rev_s = d->vel_setpoint;
    }

    if (due(d->now, &d->next_heartbeat, d->cfg.heartbeat_ms) || d->heartbeat_asked) {
        const CsHeartbeat m = {d->disarm_reason, (uint8_t)d->state, d->procedure_result, false};
        const OtkCanFrame f = cs_encode_heartbeat(d->cfg.node_id, &m);
        (void)otk_can_queue_push(tx, &f); /* the queue counts what it loses */
        d->heartbeat_asked = false;
    }
    if (due(d->now, &d->next_encoder, d->cfg.encoder_ms) || d->encoder_asked) {
        const CsEncoderEstimates m = {(float)shaft->pos_rev, (float)shaft->vel_rev_s};
        const OtkCanFrame f = cs_encode_encoder_estimates(d->cfg.node_id, &m);
        (void)otk_can_queue_push(tx, &f);
        d->encoder_asked = false;
    }
    return cmd;
}

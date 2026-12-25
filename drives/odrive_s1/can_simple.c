/* SPDX-License-Identifier: Apache-2.0 */
#include "can_simple.h"

#include <string.h>

_Static_assert(sizeof(float) == 4, "CANSimple floats are IEEE 754 binary32");

/* Little-endian whatever the host is. */
static void put_u32(uint8_t *p, uint32_t v) {
    for (int i = 0; i < 4; i++) {
        p[i] = (uint8_t)(v >> (8 * i));
    }
}

static uint32_t get_u32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put_f32(uint8_t *p, float v) {
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    put_u32(p, bits);
}

static float get_f32(const uint8_t *p) {
    const uint32_t bits = get_u32(p);
    float v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

static OtkCanFrame frame(uint8_t node, CsCmd cmd, uint8_t len) {
    OtkCanFrame f = {0};
    f.id = ((uint32_t)(node & CS_NODE_BROADCAST) << CS_CMD_BITS) | (uint32_t)cmd;
    f.len = len;
    return f;
}

static bool is(const OtkCanFrame *f, CsCmd cmd, uint8_t min_len) {
    return (f->flags & OTK_CAN_EXTENDED) == 0U && f->id <= OTK_CAN_SFF_MASK && cs_cmd(f) == (uint32_t)cmd &&
           f->len >= min_len;
}

OtkCanFrame cs_encode_heartbeat(uint8_t node, const CsHeartbeat *m) {
    OtkCanFrame f = frame(node, CS_CMD_HEARTBEAT, 8);
    put_u32(&f.data[0], m->axis_error);
    f.data[4] = m->axis_state;
    f.data[5] = m->procedure_result;
    f.data[6] = m->trajectory_done ? 1U : 0U;
    return f;
}

OtkCanFrame cs_encode_set_axis_state(uint8_t node, uint32_t requested_state) {
    OtkCanFrame f = frame(node, CS_CMD_SET_AXIS_STATE, 8);
    put_u32(&f.data[0], requested_state);
    return f;
}

OtkCanFrame cs_encode_encoder_estimates(uint8_t node, const CsEncoderEstimates *m) {
    OtkCanFrame f = frame(node, CS_CMD_GET_ENCODER_ESTIMATES, 8);
    put_f32(&f.data[0], m->pos_rev);
    put_f32(&f.data[4], m->vel_rev_s);
    return f;
}

OtkCanFrame cs_encode_set_controller_mode(uint8_t node, const CsControllerMode *m) {
    OtkCanFrame f = frame(node, CS_CMD_SET_CONTROLLER_MODE, 8);
    put_u32(&f.data[0], m->control_mode);
    put_u32(&f.data[4], m->input_mode);
    return f;
}

OtkCanFrame cs_encode_set_input_vel(uint8_t node, const CsInputVel *m) {
    OtkCanFrame f = frame(node, CS_CMD_SET_INPUT_VEL, 8);
    put_f32(&f.data[0], m->vel_rev_s);
    put_f32(&f.data[4], m->torque_ff_nm);
    return f;
}

OtkCanFrame cs_encode_estop(uint8_t node) {
    return frame(node, CS_CMD_ESTOP, 0);
}

OtkCanFrame cs_encode_clear_errors(uint8_t node) {
    return frame(node, CS_CMD_CLEAR_ERRORS, 1); /* byte 0, identify: 0, do not blink the LED */
}

OtkCanFrame cs_encode_request(uint8_t node, CsCmd cmd) {
    return frame(node, cmd, 0);
}

bool cs_decode_heartbeat(const OtkCanFrame *f, CsHeartbeat *m) {
    if (!is(f, CS_CMD_HEARTBEAT, 7)) {
        return false;
    }
    m->axis_error = get_u32(&f->data[0]);
    m->axis_state = f->data[4];
    m->procedure_result = f->data[5];
    m->trajectory_done = (f->data[6] & 1U) != 0U;
    return true;
}

bool cs_decode_set_axis_state(const OtkCanFrame *f, uint32_t *requested_state) {
    if (!is(f, CS_CMD_SET_AXIS_STATE, 4)) {
        return false;
    }
    *requested_state = get_u32(&f->data[0]);
    return true;
}

bool cs_decode_encoder_estimates(const OtkCanFrame *f, CsEncoderEstimates *m) {
    if (!is(f, CS_CMD_GET_ENCODER_ESTIMATES, 8)) {
        return false;
    }
    m->pos_rev = get_f32(&f->data[0]);
    m->vel_rev_s = get_f32(&f->data[4]);
    return true;
}

bool cs_decode_set_controller_mode(const OtkCanFrame *f, CsControllerMode *m) {
    if (!is(f, CS_CMD_SET_CONTROLLER_MODE, 8)) {
        return false;
    }
    m->control_mode = get_u32(&f->data[0]);
    m->input_mode = get_u32(&f->data[4]);
    return true;
}

bool cs_decode_set_input_vel(const OtkCanFrame *f, CsInputVel *m) {
    if (!is(f, CS_CMD_SET_INPUT_VEL, 8)) {
        return false;
    }
    m->vel_rev_s = get_f32(&f->data[0]);
    m->torque_ff_nm = get_f32(&f->data[4]);
    return true;
}

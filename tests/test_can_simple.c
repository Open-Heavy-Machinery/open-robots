/* SPDX-License-Identifier: Apache-2.0 */
/* Bytes written by hand from the tables of ODrive's CAN Protocol page, 0.6.12. */
#include <string.h>

#include "can_simple.h"
#include "check.h"

static bool same(const OtkCanFrame *f, uint32_t id, uint8_t len, const char *bytes) {
    return f->id == id && f->flags == 0U && f->len == len && memcmp(f->data, bytes, len) == 0 && otk_can_frame_valid(f);
}

int main(void) {
    /* node 40 is 0x28, and 0x28 << 5 is 0x500 */
    OtkCanFrame f = cs_encode_set_input_vel(40, &(CsInputVel){2.5f, -1.0f});
    CHECK(same(&f, 0x50D, 8, "\x00\x00\x20\x40\x00\x00\x80\xBF"));
    CsInputVel v;
    CHECK(cs_decode_set_input_vel(&f, &v) && v.vel_rev_s == 2.5f && v.torque_ff_nm == -1.0f);

    f = cs_encode_set_axis_state(40, CS_STATE_CLOSED_LOOP_CONTROL);
    CHECK(same(&f, 0x507, 8, "\x08\0\0\0\0\0\0\0"));
    uint32_t state;
    CHECK(cs_decode_set_axis_state(&f, &state) && state == 8U);
    f.len = 4; /* the only signal still fits */
    CHECK(cs_decode_set_axis_state(&f, &state));
    f.len = 3;
    CHECK(!cs_decode_set_axis_state(&f, &state));

    f = cs_encode_set_controller_mode(34, &(CsControllerMode){CS_CONTROL_VELOCITY, CS_INPUT_VEL_RAMP});
    CHECK(same(&f, 0x44B, 8, "\x02\0\0\0\x02\0\0\0"));

    f = cs_encode_heartbeat(33, &(CsHeartbeat){0x02000000U, CS_STATE_IDLE, 3, true});
    CHECK(same(&f, 0x421, 8, "\0\0\0\x02\x01\x03\x01\0"));
    CsHeartbeat h;
    CHECK(cs_decode_heartbeat(&f, &h) && h.axis_error == 0x02000000U && h.axis_state == 1U && h.procedure_result == 3U &&
          h.trajectory_done);

    f = cs_encode_encoder_estimates(36, &(CsEncoderEstimates){1.0f, -2.0f});
    CHECK(same(&f, 0x489, 8, "\0\0\x80\x3F\0\0\0\xC0"));
    CHECK(!cs_decode_set_input_vel(&f, &v)); /* another command */
    f.flags = OTK_CAN_EXTENDED;
    CsEncoderEstimates e;
    CHECK(!cs_decode_encoder_estimates(&f, &e)); /* CANSimple has 11-bit identifiers only */

    f = cs_encode_estop(40);
    CHECK(same(&f, 0x502, 0, ""));
    f = cs_encode_clear_errors(40);
    CHECK(same(&f, 0x518, 1, "\0"));

    f = cs_encode_request(36, CS_CMD_GET_ENCODER_ESTIMATES);
    CHECK(same(&f, 0x489, 0, ""));
    printf("test_can_simple: %s\n", failures == 0 ? "pass" : "FAIL");
    return failures != 0;
}

// SPDX-License-Identifier: Apache-2.0
// Our CANSimple codec against the one ODrive publishes (ODriveArduino, MIT),
// which ODrive generates from the protocol's own definitions. CMake
// downloads it (OR_ODRIVE_CROSSCHECK); no copy of it lives in this repository.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <random>

#include "ODriveEnums.h"
#include "can_helpers.hpp"
#include "can_simple_messages.hpp"

extern "C" {
#include "can_simple.h"
}
#include "check.h"

template <typename Msg>
static void same(const OtkCanFrame &ours, const Msg &theirs) {
    uint8_t buf[8] = {0};
    theirs.encode_buf(buf);
    CHECK((ours.id & CS_CMD_MASK) == Msg::cmd_id);
    CHECK(ours.len == Msg::msg_length);
    CHECK(std::memcmp(ours.data, buf, sizeof(buf)) == 0);
}

int main() {
    CHECK(int(CS_STATE_UNDEFINED) == int(AXIS_STATE_UNDEFINED));
    CHECK(int(CS_STATE_IDLE) == int(AXIS_STATE_IDLE));
    CHECK(int(CS_STATE_CLOSED_LOOP_CONTROL) == int(AXIS_STATE_CLOSED_LOOP_CONTROL));
    CHECK(CS_CONTROL_VELOCITY == CONTROL_MODE_VELOCITY_CONTROL);
    CHECK(CS_INPUT_PASSTHROUGH == INPUT_MODE_PASSTHROUGH);
    CHECK(CS_INPUT_VEL_RAMP == INPUT_MODE_VEL_RAMP);

    CHECK(CS_ERROR_ESTOP_REQUESTED == static_cast<uint32_t>(ODRIVE_ERROR_ESTOP_REQUESTED));
    CHECK(CS_RESULT_SUCCESS == static_cast<uint32_t>(PROCEDURE_RESULT_SUCCESS));
    CHECK(CS_RESULT_DISARMED == static_cast<uint32_t>(PROCEDURE_RESULT_DISARMED));
    CHECK((cs_encode_estop(1).id & CS_CMD_MASK) == Estop_msg_t::cmd_id);
    CHECK(cs_encode_estop(1).len == Estop_msg_t::msg_length);
    same(cs_encode_clear_errors(1), Clear_Errors_msg_t());

    std::mt19937 rng(1);
    std::uniform_real_distribution<float> real(-1000.0f, 1000.0f);
    const int rounds = 10000;
    for (int i = 0; i < rounds; i++) {
        const uint8_t node = static_cast<uint8_t>(rng() % 63U);

        Heartbeat_msg_t hb;
        hb.Axis_Error = static_cast<uint32_t>(rng());
        hb.Axis_State = static_cast<uint8_t>(rng());
        hb.Procedure_Result = static_cast<uint8_t>(rng());
        hb.Trajectory_Done_Flag = static_cast<uint8_t>(rng() & 1U);
        const CsHeartbeat h = {hb.Axis_Error, hb.Axis_State, hb.Procedure_Result, hb.Trajectory_Done_Flag != 0};
        same(cs_encode_heartbeat(node, &h), hb);

        Set_Axis_State_msg_t st;
        st.Axis_Requested_State = static_cast<uint32_t>(rng());
        same(cs_encode_set_axis_state(node, st.Axis_Requested_State), st);

        Get_Encoder_Estimates_msg_t en;
        en.Pos_Estimate = real(rng);
        en.Vel_Estimate = real(rng);
        const CsEncoderEstimates e = {en.Pos_Estimate, en.Vel_Estimate};
        const OtkCanFrame ef = cs_encode_encoder_estimates(node, &e);
        same(ef, en);
        CHECK(ef.id == (static_cast<uint32_t>(node) << 5 | en.cmd_id));

        Set_Controller_Mode_msg_t cm;
        cm.Control_Mode = static_cast<uint32_t>(rng());
        cm.Input_Mode = static_cast<uint32_t>(rng());
        const CsControllerMode m = {cm.Control_Mode, cm.Input_Mode};
        same(cs_encode_set_controller_mode(node, &m), cm);

        Set_Input_Vel_msg_t iv;
        iv.Input_Vel = real(rng);
        iv.Input_Torque_FF = real(rng);
        const CsInputVel v = {iv.Input_Vel, iv.Input_Torque_FF};
        const OtkCanFrame vf = cs_encode_set_input_vel(node, &v);
        same(vf, iv);

        // And back: what we decode is what they encoded.
        CsInputVel back;
        CHECK(cs_decode_set_input_vel(&vf, &back) && back.vel_rev_s == iv.Input_Vel &&
              back.torque_ff_nm == iv.Input_Torque_FF);
    }
    std::printf("crosscheck_odrive: %s, 7 messages, %d rounds\n", failures == 0 ? "pass" : "FAIL", rounds);
    return failures != 0;
}

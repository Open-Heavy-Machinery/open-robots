/* SPDX-License-Identifier: Apache-2.0 */
#include <math.h>
#include <string.h>

#include "can_simple.h"
#include "check.h"
#include "mecanum4.h"
#include "reference.h"

/* Against the textbook formulas of a four-wheel mecanum base. */
static void test_kinematics(void) {
    const double k = 0.195 + 0.195, r = 0.0762;
    for (int i = 0; i < 27; i++) {
        const OrTwist t = {(i % 3 - 1) * 0.4, (i / 3 % 3 - 1) * 0.3, (i / 9 - 1) * 1.1};
        const double want[4] = {(t.vx_m_s - t.vy_m_s - k * t.wz_rad_s) / r, (t.vx_m_s + t.vy_m_s + k * t.wz_rad_s) / r,
                                (t.vx_m_s + t.vy_m_s - k * t.wz_rad_s) / r, (t.vx_m_s - t.vy_m_s + k * t.wz_rad_s) / r};
        for (int w = 0; w < 4; w++) {
            CHECK(fabs(or_wheel_speed(&MECANUM4[w], &t) - want[w]) < 1e-9);
        }
    }
    const OrTwist forward = {r, 0.0, 0.0}; /* 1 rad/s at each wheel; the left motors are mounted the other way */
    CHECK(fabs(or_motor_speed(&MECANUM4[0], &forward) + 9.0 / OR_RAD_PER_REV) < 1e-12);
    CHECK(fabs(or_motor_speed(&MECANUM4[1], &forward) - 9.0 / OR_RAD_PER_REV) < 1e-12);
}

static OrReference c;
static OtkCanQueue tx;

static size_t count(CsCmd cmd) {
    size_t n = 0;
    for (size_t i = 0; i < otk_can_queue_count(&tx); i++) {
        n += cs_cmd(otk_can_queue_at(&tx, i)) == (uint32_t)cmd ? 1U : 0U;
    }
    return n;
}

static void run(int ms, OrInput in) {
    otk_can_queue_clear(&tx);
    for (int i = 0; i < ms; i++) {
        or_reference_step(&c, OTK_NS_PER_MS, &in, &tx);
    }
}

static void heartbeats(size_t from, size_t to, CsAxisState state) {
    for (size_t i = from; i < to; i++) {
        const OtkCanFrame f = cs_encode_heartbeat(MECANUM4[i].can_node, &(CsHeartbeat){.axis_state = (uint8_t)state});
        or_reference_receive(&c, &f);
    }
}

static void test_states(void) {
    const OrInput off = {0}, on = {.enable = true, .twist = {0.4, 0.0, 0.0}};
    OrInput estop = on;
    estop.estop = true;
    CHECK(!or_reference_init(&c, MECANUM4, 0) && !or_reference_init(&c, MECANUM4, OR_MAX_WHEELS + 1U));
    CHECK(or_reference_init(&c, MECANUM4, 4));
    otk_can_queue_init(&tx, OTK_CAN_QUEUE_MAX);
    run(50, off);
    CHECK(otk_can_queue_count(&tx) == 0U);

    run(1, on);
    CHECK(c.state == OR_ARMING && count(CS_CMD_SET_AXIS_STATE) == 4U);
    heartbeats(0, 3, CS_STATE_CLOSED_LOOP_CONTROL);
    run(100, on); /* asks the missing one again, and moves nothing until it answers */
    CHECK(c.state == OR_ARMING && count(CS_CMD_SET_AXIS_STATE) == 1U && count(CS_CMD_SET_INPUT_VEL) == 1U);
    heartbeats(3, 4, CS_STATE_CLOSED_LOOP_CONTROL);
    run(100, on);
    CHECK(c.state == OR_RUNNING && count(CS_CMD_SET_INPUT_VEL) == 40U);

    run(1, estop);
    CHECK(c.state == OR_STOPPED && otk_can_queue_count(&tx) == 1U && otk_can_queue_at(&tx, 0)->id == 0x7E2U);
    run(500, on); /* released, and still asked to move */
    CHECK(c.state == OR_STOPPED && otk_can_queue_count(&tx) == 0U);
    run(1, off);
    run(1, on);
    CHECK(c.state == OR_ARMING);

    heartbeats(0, 4, CS_STATE_CLOSED_LOOP_CONTROL);
    run(20, on);
    CHECK(c.state == OR_RUNNING);
    heartbeats(2, 3, CS_STATE_IDLE); /* one drive lets go */
    run(100, on);
    CHECK(c.state == OR_STOPPED && count(CS_CMD_SET_AXIS_STATE) == 4U && count(CS_CMD_SET_INPUT_VEL) == 0U);
}

int main(void) {
    test_kinematics();
    test_states();
    printf("test_controller: %s\n", failures == 0 ? "pass" : "FAIL");
    return failures != 0;
}

/* SPDX-License-Identifier: Apache-2.0 */
#include <math.h>
#include <string.h>

#include "check.h"
#include "odrive_s1.h"

#define NODE 40U

typedef struct {
    OdriveS1 d;
    OdriveS1Shaft shaft;
    OdriveS1Command cmd;
    OtkCanQueue tx;
    int heartbeats, estimates;
    CsHeartbeat heartbeat;
    CsEncoderEstimates estimate;
    uint64_t hash; /* of every frame sent, with its step */
} Bench;

static OdriveS1Config config(uint32_t input_mode) {
    const OdriveS1Config c = {.node_id = NODE, .mode = {CS_CONTROL_VELOCITY, input_mode}, .vel_ramp_rate = 5.0,
                              .heartbeat_ms = ODRIVE_S1_HEARTBEAT_MS, .encoder_ms = ODRIVE_S1_ENCODER_MS};
    return c;
}

static void start(Bench *b, uint32_t input_mode) {
    memset(b, 0, sizeof(*b));
    const OdriveS1Config c = config(input_mode);
    CHECK(odrive_s1_init(&b->d, &c));
    otk_can_queue_init(&b->tx, 8);
}

static void send(Bench *b, OtkCanFrame f) {
    odrive_s1_receive(&b->d, &f);
}

/* An ideal shaft that keeps its speed when the drive lets go. */
static void run(Bench *b, int ms) {
    for (int i = 0; i < ms; i++) {
        b->cmd = odrive_s1_step(&b->d, OTK_NS_PER_MS, &b->shaft, &b->tx);
        for (size_t k = 0; k < otk_can_queue_count(&b->tx); k++) {
            const OtkCanFrame *f = otk_can_queue_at(&b->tx, k);
            b->heartbeats += cs_decode_heartbeat(f, &b->heartbeat) ? 1 : 0;
            b->estimates += cs_decode_encoder_estimates(f, &b->estimate) ? 1 : 0;
            CHECK(cs_node(f) == NODE);
            for (size_t j = 0; j < f->len; j++) {
                b->hash = (b->hash ^ f->data[j] ^ f->id ^ b->d.now) * UINT64_C(1099511628211);
            }
        }
        otk_can_queue_clear(&b->tx);
        if (b->cmd.powered) {
            b->shaft.vel_rev_s = b->cmd.vel_rev_s;
        }
        b->shaft.pos_rev += b->shaft.vel_rev_s * 1e-3;
    }
}

static void drive_at(Bench *b, float vel) {
    send(b, cs_encode_set_input_vel(NODE, &(CsInputVel){vel, 0.0f}));
}

static void close_loop(Bench *b) {
    send(b, cs_encode_set_axis_state(NODE, CS_STATE_CLOSED_LOOP_CONTROL));
}

static void test_idle_does_not_move(void) {
    Bench b;
    start(&b, CS_INPUT_VEL_RAMP);
    drive_at(&b, 2.0f);
    run(&b, 1000);
    CHECK(!b.cmd.powered && b.shaft.pos_rev == 0.0);
    CHECK(b.heartbeats == 10 && b.estimates == 100); /* the documented 100 ms and 10 ms */
    CHECK(b.heartbeat.axis_state == CS_STATE_IDLE && b.heartbeat.axis_error == 0U);
}

static void test_ramp(void) {
    Bench b;
    start(&b, CS_INPUT_VEL_RAMP);
    close_loop(&b);
    drive_at(&b, 2.0f); /* at 5 rev/s^2: 0.4 s */
    run(&b, 200);
    CHECK(fabs(b.cmd.vel_rev_s - 1.0) < 1e-9);
    run(&b, 199);
    CHECK(b.cmd.vel_rev_s < 2.0);
    run(&b, 2);
    CHECK(b.cmd.vel_rev_s == 2.0);
    drive_at(&b, -1.0f); /* 3 rev/s away: 0.6 s, through zero */
    run(&b, 400);
    CHECK(fabs(b.cmd.vel_rev_s) < 1e-9);
    run(&b, 210);
    CHECK(b.cmd.vel_rev_s == -1.0);
    CHECK(b.heartbeat.axis_state == CS_STATE_CLOSED_LOOP_CONTROL);
    CHECK(b.estimate.vel_rev_s == -1.0f && fabs((double)b.estimate.pos_rev - b.shaft.pos_rev) < 0.02);
}

static void test_passthrough_and_mode_change(void) {
    Bench b;
    start(&b, CS_INPUT_VEL_RAMP);
    send(&b, cs_encode_set_controller_mode(NODE, &(CsControllerMode){CS_CONTROL_VELOCITY, CS_INPUT_PASSTHROUGH}));
    close_loop(&b);
    drive_at(&b, 2.0f);
    run(&b, 1);
    CHECK(b.cmd.vel_rev_s == 2.0);
}

static void test_idle_lets_go(void) {
    Bench b;
    start(&b, CS_INPUT_VEL_RAMP);
    close_loop(&b);
    drive_at(&b, 2.0f);
    run(&b, 500);
    send(&b, cs_encode_set_axis_state(NODE, CS_STATE_IDLE));
    run(&b, 100);
    CHECK(!b.cmd.powered && b.heartbeat.axis_state == CS_STATE_IDLE && b.shaft.vel_rev_s == 2.0);
    close_loop(&b); /* back on while the shaft still turns: no jump */
    drive_at(&b, 0.0f);
    run(&b, 1);
    CHECK(fabs(b.cmd.vel_rev_s - 1.995) < 1e-9);
}

static void test_addressing(void) {
    Bench b;
    start(&b, CS_INPUT_VEL_RAMP);
    send(&b, cs_encode_set_axis_state(NODE + 1U, CS_STATE_CLOSED_LOOP_CONTROL));
    OtkCanFrame f = cs_encode_set_axis_state(NODE, CS_STATE_CLOSED_LOOP_CONTROL);
    f.flags = OTK_CAN_EXTENDED;
    send(&b, f);
    run(&b, 1);
    CHECK(!b.cmd.powered && b.d.accepted == 0U && b.d.unsupported == 0U && b.d.malformed == 0U);
    send(&b, cs_encode_set_axis_state(CS_NODE_BROADCAST, CS_STATE_CLOSED_LOOP_CONTROL));
    run(&b, 1);
    CHECK(b.cmd.powered && b.d.accepted == 1U);
}

static void test_nothing_is_dropped_in_silence(void) {
    Bench b;
    start(&b, CS_INPUT_VEL_RAMP);
    close_loop(&b);
    drive_at(&b, 1.0f);
    run(&b, 300);
    drive_at(&b, NAN);
    drive_at(&b, INFINITY);
    OtkCanFrame f = cs_encode_set_input_vel(NODE, &(CsInputVel){9.0f, 0.0f});
    f.len = 4;
    send(&b, f);
    CHECK(b.d.malformed == 3U);
    send(&b, cs_encode_set_controller_mode(NODE, &(CsControllerMode){3U, 1U})); /* position control */
    send(&b, cs_encode_set_axis_state(NODE, 3U));                               /* calibration */
    f = cs_encode_request(NODE, (CsCmd)0x17);                                   /* bus voltage and current */
    send(&b, f);
    CHECK(b.d.unsupported == 3U && b.d.last_unsupported_id == 0x517U);
    run(&b, 300);
    CHECK(b.cmd.powered && b.cmd.vel_rev_s == 1.0);
}

static void test_estop(void) {
    Bench b;
    start(&b, CS_INPUT_VEL_RAMP);
    send(&b, cs_encode_estop(NODE)); /* already idle: nothing to disarm */
    run(&b, 100);
    CHECK(b.heartbeat.axis_error == 0U);
    close_loop(&b);
    drive_at(&b, 2.0f);
    run(&b, 500);
    send(&b, cs_encode_estop(CS_NODE_BROADCAST));
    run(&b, 1);
    CHECK(!b.cmd.powered); /* in the same step */
    drive_at(&b, 2.0f);
    run(&b, 100);
    CHECK(!b.cmd.powered && b.heartbeat.axis_state == CS_STATE_IDLE);
    CHECK(b.heartbeat.axis_error == CS_ERROR_ESTOP_REQUESTED && b.heartbeat.procedure_result == CS_RESULT_DISARMED);
    close_loop(&b); /* ODrive: the reason "does not prevent the axis from getting re-armed" */
    run(&b, 100);
    CHECK(b.cmd.powered && b.heartbeat.axis_error == CS_ERROR_ESTOP_REQUESTED);
    send(&b, cs_encode_clear_errors(NODE));
    run(&b, 100);
    CHECK(b.cmd.powered && b.heartbeat.axis_error == 0U && b.heartbeat.procedure_result == CS_RESULT_SUCCESS);
}

static void test_requests(void) {
    Bench b;
    memset(&b, 0, sizeof(b));
    OdriveS1Config c = config(CS_INPUT_VEL_RAMP);
    c.heartbeat_ms = 0;
    c.encoder_ms = 0;
    CHECK(odrive_s1_init(&b.d, &c));
    otk_can_queue_init(&b.tx, 8);
    run(&b, 1000);
    CHECK(b.heartbeats == 0 && b.estimates == 0);
    send(&b, cs_encode_request(NODE, CS_CMD_HEARTBEAT));
    send(&b, cs_encode_request(NODE, CS_CMD_GET_ENCODER_ESTIMATES));
    run(&b, 10);
    CHECK(b.heartbeats == 1 && b.estimates == 1);
}

static void test_bad_configurations(void) {
    OdriveS1 d;
    OdriveS1Config c = config(CS_INPUT_VEL_RAMP);
    c.node_id = CS_NODE_BROADCAST;
    CHECK(!odrive_s1_init(&d, &c));
    c = config(CS_INPUT_VEL_RAMP);
    c.vel_ramp_rate = 0.0;
    CHECK(!odrive_s1_init(&d, &c));
    c = config(5U); /* trapezoidal trajectory */
    CHECK(!odrive_s1_init(&d, &c));
}

static uint64_t one_run(void) {
    Bench b;
    start(&b, CS_INPUT_VEL_RAMP);
    close_loop(&b);
    for (int i = 0; i < 50; i++) {
        drive_at(&b, (float)sin(i * 0.3) * 3.0f);
        run(&b, 37);
    }
    return b.hash;
}

int main(void) {
    test_idle_does_not_move();
    test_ramp();
    test_passthrough_and_mode_change();
    test_idle_lets_go();
    test_addressing();
    test_nothing_is_dropped_in_silence();
    test_estop();
    test_requests();
    test_bad_configurations();
    CHECK(one_run() == one_run());
    printf("test_odrive_s1: %s\n", failures == 0 ? "pass" : "FAIL");
    return failures != 0;
}

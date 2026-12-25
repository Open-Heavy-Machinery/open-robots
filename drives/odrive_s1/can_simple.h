/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file can_simple.h
 * @brief The part of ODrive's CANSimple protocol that open-robots speaks:
 *        frames in, values out, and back.
 *
 * Source: ODrive documentation 0.6.12, "CAN Protocol",
 * https://docs.odriverobotics.com/v/0.6.12/manual/can-protocol.html
 * (read 2026-12-25). tests/crosscheck_odrive.cpp compares every message here
 * with the codec that ODrive publishes.
 *
 * Both ends use it: the simulated drive and whoever commands it. ISO C11, no
 * operating system.
 */

#ifndef OPEN_ROBOTS_CAN_SIMPLE_H
#define OPEN_ROBOTS_CAN_SIMPLE_H

#include <stdbool.h>
#include <stdint.h>

#include <opentick/can.h>

/** @brief The identifier is `(node_id << 5) | cmd_id`, in 11 bits. */
#define CS_CMD_BITS 5U
#define CS_CMD_MASK 0x1FU
/** @brief As a destination, every drive; as a drive's own ID, "not addressed yet". */
#define CS_NODE_BROADCAST 0x3FU

/** @brief Command IDs. */
typedef enum {
    CS_CMD_HEARTBEAT = 0x01,             /**< drive to host */
    CS_CMD_ESTOP = 0x02,                 /**< host to drive */
    CS_CMD_SET_AXIS_STATE = 0x07,        /**< host to drive */
    CS_CMD_GET_ENCODER_ESTIMATES = 0x09, /**< drive to host */
    CS_CMD_SET_CONTROLLER_MODE = 0x0B,   /**< host to drive */
    CS_CMD_SET_INPUT_VEL = 0x0D,         /**< host to drive */
    CS_CMD_CLEAR_ERRORS = 0x18           /**< host to drive */
} CsCmd;

/** @brief ODrive.Axis.AxisState, the values used here. */
typedef enum {
    CS_STATE_UNDEFINED = 0, /**< as a request: "will fall through to idle" */
    CS_STATE_IDLE = 1,
    CS_STATE_CLOSED_LOOP_CONTROL = 8
} CsAxisState;

/** @brief ODrive.Error, the value used here. */
#define CS_ERROR_ESTOP_REQUESTED 0x02000000U

/** @brief ODrive.ProcedureResult, the values used here. */
#define CS_RESULT_SUCCESS 0U
#define CS_RESULT_DISARMED 3U /**< "a fault was encountered and the axis has been disarmed" */

/** @brief ODrive.Controller.ControlMode, the value used here. */
#define CS_CONTROL_VELOCITY 2U

/** @brief ODrive.Controller.InputMode, the values used here. */
#define CS_INPUT_PASSTHROUGH 1U /**< the setpoint is the input */
#define CS_INPUT_VEL_RAMP 2U    /**< the setpoint moves to the input at vel_ramp_rate */

typedef struct {
    uint32_t axis_error; /**< the active errors and the reason of the last disarm */
    uint8_t axis_state;
    uint8_t procedure_result;
    bool trajectory_done;
} CsHeartbeat;

typedef struct {
    float pos_rev;
    float vel_rev_s;
} CsEncoderEstimates;

typedef struct {
    uint32_t control_mode;
    uint32_t input_mode;
} CsControllerMode;

typedef struct {
    float vel_rev_s;
    float torque_ff_nm;
} CsInputVel;

static inline uint32_t cs_node(const OtkCanFrame *f) {
    return f->id >> CS_CMD_BITS;
}

static inline uint32_t cs_cmd(const OtkCanFrame *f) {
    return f->id & CS_CMD_MASK;
}

/** @name Encoders: payloads are 8 bytes, unused ones 0; Estop has none, Clear_Errors 1.
 * @{ */
OtkCanFrame cs_encode_heartbeat(uint8_t node, const CsHeartbeat *m);
OtkCanFrame cs_encode_estop(uint8_t node);
OtkCanFrame cs_encode_set_axis_state(uint8_t node, uint32_t requested_state);
OtkCanFrame cs_encode_encoder_estimates(uint8_t node, const CsEncoderEstimates *m);
OtkCanFrame cs_encode_set_controller_mode(uint8_t node, const CsControllerMode *m);
OtkCanFrame cs_encode_set_input_vel(uint8_t node, const CsInputVel *m);
OtkCanFrame cs_encode_clear_errors(uint8_t node);
/** @brief Asks for a Get_ message or a heartbeat: the same ID, no payload. */
OtkCanFrame cs_encode_request(uint8_t node, CsCmd cmd);
/** @} */

/**
 * @name Decoders
 * False if the frame is not that message, or is too short to hold its signals.
 * They do not look at the node ID.
 * @{ */
bool cs_decode_heartbeat(const OtkCanFrame *f, CsHeartbeat *m);
bool cs_decode_set_axis_state(const OtkCanFrame *f, uint32_t *requested_state);
bool cs_decode_encoder_estimates(const OtkCanFrame *f, CsEncoderEstimates *m);
bool cs_decode_set_controller_mode(const OtkCanFrame *f, CsControllerMode *m);
bool cs_decode_set_input_vel(const OtkCanFrame *f, CsInputVel *m);
/** @} */

#endif /* OPEN_ROBOTS_CAN_SIMPLE_H */

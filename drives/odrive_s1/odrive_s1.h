/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file odrive_s1.h
 * @brief A simulated ODrive S1 in velocity control, as seen from its CAN bus.
 *
 * Frames and the shaft's measured motion go in; frames and the speed the shaft
 * should have come out. It knows nothing about who turns the shaft (an ideal
 * one, MuJoCo, another simulator), about sockets, or about the wall clock.
 *
 *     while (running) {
 *         for each frame f on the bus: odrive_s1_receive(&d, &f);
 *         cmd = odrive_s1_step(&d, dt, &shaft, &tx);   // tx: what the drive sends
 *         the physics follows cmd for dt and measures `shaft` again
 *     }
 *
 * What it models and what it leaves out: README.md, in this directory.
 */

#ifndef OPEN_ROBOTS_ODRIVE_S1_H
#define OPEN_ROBOTS_ODRIVE_S1_H

#include <stdbool.h>
#include <stdint.h>

#include <opentick/can.h>
#include <opentick/timebase.h>

#include "can_simple.h"

/** @brief Defaults of ODrive 0.6.12 (CAN Protocol, "Cyclic Messages"). */
#define ODRIVE_S1_HEARTBEAT_MS 100U
#define ODRIVE_S1_ENCODER_MS 10U

/** @brief What a real drive keeps in its saved configuration. */
typedef struct {
    uint8_t node_id;          /**< 0 to 0x3E */
    CsControllerMode mode;    /**< until a Set_Controller_Mode changes it */
    double vel_ramp_rate;     /**< rev/s^2, for CS_INPUT_VEL_RAMP; more than 0 */
    uint32_t heartbeat_ms;    /**< period of the heartbeat; 0 disables it */
    uint32_t encoder_ms;      /**< period of the encoder estimates; 0 disables them */
} OdriveS1Config;

/** @brief The motor's shaft, before any gearbox. */
typedef struct {
    double pos_rev;
    double vel_rev_s;
} OdriveS1Shaft;

/** @brief What the drive does to the shaft. */
typedef struct {
    bool powered;     /**< false: the motor is off and the shaft turns freely */
    double vel_rev_s; /**< the speed to hold while powered; 0 otherwise */
} OdriveS1Command;

typedef struct {
    OdriveS1Config cfg;
    CsControllerMode mode;
    CsAxisState state;
    uint32_t disarm_reason;  /**< CS_ERROR_*: why it last let go by itself, until cleared */
    uint8_t procedure_result; /**< CS_RESULT_* */
    double input_vel;     /**< rev/s, the last one commanded */
    double vel_setpoint;  /**< rev/s, after the ramp */
    double shaft_vel;     /**< rev/s, at the last step */
    OtkNs now;
    OtkNs next_heartbeat;
    OtkNs next_encoder;
    bool heartbeat_asked;
    bool encoder_asked;
    /* Nothing addressed to the drive is dropped in silence. */
    uint32_t accepted;    /**< frames acted on */
    uint32_t unsupported; /**< frames a real drive would act on and this one does not */
    uint32_t malformed;   /**< frames too short, or with a speed that is not a number */
    uint32_t last_unsupported_id;
} OdriveS1;

/** @brief Starts idle at t = 0. False if the configuration is not valid. */
bool odrive_s1_init(OdriveS1 *d, const OdriveS1Config *cfg);

/** @brief Hands the drive a frame from the bus. Frames for other nodes have no effect. */
void odrive_s1_receive(OdriveS1 *d, const OtkCanFrame *f);

/**
 * @brief Advances the drive by @p dt.
 * @param shaft the shaft's motion as measured now
 * @param tx    gets the frames the drive sends in this step
 * @return what the shaft should do from now until the next step
 */
OdriveS1Command odrive_s1_step(OdriveS1 *d, OtkNs dt, const OdriveS1Shaft *shaft, OtkCanQueue *tx);

#endif /* OPEN_ROBOTS_ODRIVE_S1_H */

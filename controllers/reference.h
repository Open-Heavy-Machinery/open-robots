/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file reference.h
 * @brief A reference controller for a base on ODrive S1 drives: a twist in,
 *        CANSimple frames out. It is an example of what a team's own
 *        controller does, and what CI runs in its place.
 *
 *     off -- enable --> arming -- every drive in closed loop --> running
 *      ^                   |                                        |
 *      '-- enable off -----+----------------------------------------+
 *                          '-- estop, or a drive lets go --> stopped
 *
 * `stopped` stays until enable goes off and on again: an ODrive would accept
 * being armed right after an Estop, so remembering it is up to the controller.
 *
 * ISO C11: no operating system, no clock, no sockets.
 */
#ifndef OPEN_ROBOTS_REFERENCE_H
#define OPEN_ROBOTS_REFERENCE_H

#include <stdbool.h>
#include <stddef.h>

#include <opentick/can.h>
#include <opentick/timebase.h>

#include "wheel.h"

#define OR_MAX_WHEELS 8U
#define OR_COMMAND_NS (10U * OTK_NS_PER_MS) /**< it commands the drives at 100 Hz */
#define OR_ARM_NS (100U * OTK_NS_PER_MS)    /**< and asks the ones not yet armed at 10 Hz */

typedef enum { OR_OFF = 0, OR_ARMING, OR_RUNNING, OR_STOPPED } OrState;

typedef struct {
    bool enable;
    bool estop;
    OrTwist twist;
} OrInput;

typedef struct {
    const OrWheel *wheels;
    size_t n;
    OrState state;
    bool closed_loop[OR_MAX_WHEELS]; /**< by each drive's last heartbeat */
    bool let_go;                     /**< a drive left closed loop while running */
    OtkNs now, next_command, next_arm;
} OrReference;

/** @brief False if @p n is 0 or more than OR_MAX_WHEELS. @p wheels must outlive the controller. */
bool or_reference_init(OrReference *c, const OrWheel *wheels, size_t n);

/** @brief Hands it a frame from the bus. */
void or_reference_receive(OrReference *c, const OtkCanFrame *f);

/** @brief Advances it by @p dt; @p tx gets the frames it sends. */
void or_reference_step(OrReference *c, OtkNs dt, const OrInput *in, OtkCanQueue *tx);

#endif /* OPEN_ROBOTS_REFERENCE_H */

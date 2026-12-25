/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file wheel.h
 * @brief One wheel of any base on mecanum or omni wheels, and the inverse
 *        kinematics. The same formula as open_robots/kinematics.py, which
 *        explains it.
 */
#ifndef OPEN_ROBOTS_WHEEL_H
#define OPEN_ROBOTS_WHEEL_H

#include <math.h>
#include <stdint.h>

typedef struct {
    const char *name;
    double x_m, y_m;        /**< from the base's centre: x forward, y left */
    double heading_rad;     /**< the direction it rolls in, from x towards y */
    double roller_rad;      /**< from the axle to the roller's axis at the floor */
    double radius_m;
    double motor_per_wheel; /**< turns of the motor per forward turn of the wheel, with its sign */
    uint8_t can_node;
} OrWheel;

/** @brief The base's motion: forward, to the left, anticlockwise from above. */
typedef struct {
    double vx_m_s, vy_m_s, wz_rad_s;
} OrTwist;

/** @brief The speed of the wheel, in rad/s, that moves the base with @p t. */
static inline double or_wheel_speed(const OrWheel *w, const OrTwist *t) {
    const double s = sin(w->roller_rad), c = cos(w->roller_rad);
    const double dx = s * cos(w->heading_rad) - c * sin(w->heading_rad);
    const double dy = s * sin(w->heading_rad) + c * cos(w->heading_rad);
    return (dx * (t->vx_m_s - t->wz_rad_s * w->y_m) + dy * (t->vy_m_s + t->wz_rad_s * w->x_m)) / (w->radius_m * s);
}

#define OR_RAD_PER_REV 6.283185307179586

/** @brief The same, in rev/s of its motor: what its drive is told. */
static inline double or_motor_speed(const OrWheel *w, const OrTwist *t) {
    return or_wheel_speed(w, t) * w->motor_per_wheel / OR_RAD_PER_REV;
}

#endif /* OPEN_ROBOTS_WHEEL_H */

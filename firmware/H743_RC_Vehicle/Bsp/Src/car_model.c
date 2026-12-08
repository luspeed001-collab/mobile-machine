/* See car_model.h. Inverse kinematics adapted from WPILib (Copyright (c) FIRST
 * and other WPILib contributors); licence with the reference port WPILib_C_Swerve. */
#include "car_model.h"
#include <math.h>

#define DEG_PER_RAD 57.29577951f

static const float axis_x[CAR_WHEELS] = {CAR_AXIS_X_M, -CAR_AXIS_X_M, -CAR_AXIS_X_M, CAR_AXIS_X_M};
/* The installed steering convention is laterally mirrored relative to the
 * mathematical positive-y convention: positive curvature puts the physical
 * right pair on the inside of the turn.  Keep x (and therefore front/rear
 * steering signs) unchanged, but mirror y so angle magnitude and rolling
 * speed are assigned to the correct physical side. */
static const float axis_y[CAR_WHEELS] = {CAR_AXIS_Y_M, CAR_AXIS_Y_M, -CAR_AXIS_Y_M, -CAR_AXIS_Y_M};

int car_wheels(float curvature, CarWheels *out)
{
    float along[CAR_WHEELS], across[CAR_WHEELS], speed[CAR_WHEELS], peak = 0.0f;
    int i;
    /* Written so that a NaN fails too. */
    if (!out || !(curvature > -CAR_CURVATURE_MAX && curvature < CAR_CURVATURE_MAX)) return 0;
    for (i = 0; i < CAR_WHEELS; i++) {
        /* WPILib's module velocity for vx = 1, vy = 0, omega = curvature: the
         * velocity of the steering axis, per unit of forward speed. */
        along[i] = 1.0f - curvature * axis_y[i];
        across[i] = curvature * axis_x[i];
        /* The axle line passes through the steering axis, so the angle is that
         * of the axis' velocity. The wheel itself stands beside the axis, on
         * the outside: a left-hand wheel is that much nearer to a turning
         * centre on the left and rolls slower, a right-hand one faster. */
        speed[i] = sqrtf(along[i] * along[i] + across[i] * across[i]) -
                   (axis_y[i] > 0.0f ? CAR_WHEEL_OFFSET_M : -CAR_WHEEL_OFFSET_M) * curvature;
        if (speed[i] > peak) peak = speed[i];
    }
    /* Within the allowed curvature every `along` and every speed is positive. */
    for (i = 0; i < CAR_WHEELS; i++) {
        out->angle_deg[i] = atanf(across[i] / along[i]) * DEG_PER_RAD;
        /* WPILib desaturates to a top speed; here the fastest wheel is the reference. */
        out->speed[i] = speed[i] / peak;
    }
    return 1;
}

float car_curvature_limit(const float low_deg[CAR_WHEELS], const float high_deg[CAR_WHEELS], int left)
{
    /* Every wheel's angle grows steadily with the curvature: halve the interval. */
    float good = 0.0f, bad = left ? CAR_CURVATURE_MAX : -CAR_CURVATURE_MAX, middle;
    CarWheels wheels;
    int i, step, ok;
    for (step = 0; step < 18; step++) {
        middle = step ? (good + bad) * 0.5f : 0.0f;
        ok = car_wheels(middle, &wheels);
        for (i = 0; ok && i < CAR_WHEELS; i++)
            if (wheels.angle_deg[i] < low_deg[i] || wheels.angle_deg[i] > high_deg[i]) ok = 0;
        if (ok) good = middle;
        else if (!step) return 0.0f; /* not even straight ahead */
        else bad = middle;
    }
    return good;
}

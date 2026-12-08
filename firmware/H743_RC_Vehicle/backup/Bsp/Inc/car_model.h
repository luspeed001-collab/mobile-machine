/* Car-like steering of the four-wheel-steer vehicle: from the curvature of the
 * path to each wheel's steering angle and share of the speed.
 *
 * The inverse kinematics (velocity of each steering axis = body velocity +
 * rotation x position, angle = atan2, speeds scaled to the fastest wheel) are
 * those of WPILib's SwerveDriveKinematics, by way of the C port kept with the
 * project's reference code (WPILib_C_Swerve). Copyright (c) FIRST and other
 * WPILib contributors; licence in LICENSE-WPILib.txt in that directory.
 *
 * Pure arithmetic: no motor commands, limits or fault handling.
 */
#ifndef CAR_MODEL_H
#define CAR_MODEL_H

#define CAR_WHEELS 4
/* Measured from the vehicle STEP of 2026-12-05: the four steering axes stand
 * at (+/-385.520742, +/-385.520742) mm about the centre.  The wheel centre
 * plane intersects the steering axis in this revision. Wheel diameter 206 mm. */
#define CAR_AXIS_X_M 0.385520742f
#define CAR_AXIS_Y_M 0.385520742f
#define CAR_WHEEL_OFFSET_M 0.0f
#define CAR_WHEEL_RADIUS_M 0.103f
/* The turning centre stays outside the wheels: 1 / 0.403 m would put it on them. */
#define CAR_CURVATURE_MAX 1.9f

/* Wheel order is the steering node order: 0 right front, 1 right rear,
 * 2 left rear, 3 left front. x forward, y to the left, angles in degrees with
 * left positive and 0 straight ahead. */
typedef struct {
    float angle_deg[CAR_WHEELS];
    float speed[CAR_WHEELS];   /* rolling speed as a fraction of the fastest wheel's, 0..1 */
} CarWheels;

/* The turning centre lies on the line through the vehicle's centre across it,
 * 1 / curvature metres to the left (negative: to the right); front and rear
 * wheels steer opposite ways. Returns 0 and leaves the output alone unless
 * -CAR_CURVATURE_MAX < curvature < CAR_CURVATURE_MAX. */
int car_wheels(float curvature, CarWheels *out);

/* The tightest curvature to the left (left != 0) or to the right at which
 * every wheel still stands within [low_deg, high_deg]; 0 if none does. */
float car_curvature_limit(const float low_deg[CAR_WHEELS], const float high_deg[CAR_WHEELS], int left);

#endif

#include "mbot_odometry.h"
#include <math.h>
#include <stdbool.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

void mbot_calculate_odometry(float vx, float vy, float wz, float dt, float* x, float* y, float* theta) {
    // Update pose
    *x += vx * dt * cos(*theta) - vy * dt * sin(*theta);
    *y += vx * dt * sin(*theta) + vy * dt * cos(*theta);
    *theta += wz * dt;

    // Normalize theta to [-pi, pi]
    while (*theta > PI) *theta -= 2.0 * PI;
    while (*theta <= -PI) *theta += 2.0 * PI;
}

/*
 * Gyrodometry (Borenstein & Feng, 1996)
 *
 * Wheel odometry measures translation well but its heading suffers from wheel slip and
 * an imperfect wheel base. The gyro measures heading change well but drifts slowly.
 * For every step we compare both heading increments: when they disagree by more than a
 * threshold the wheels are probably slipping and the gyro is trusted, otherwise the
 * (drift free) wheel estimate is used. The gyro bias is estimated online whenever the
 * robot is standing still.
 *
 * The pose is integrated with the mid-point heading, which is exact for constant
 * curvature over the step.
 */
static float gyro_bias_z = 0.0f;
static int   gyro_bias_samples = 0;

void mbot_reset_gyrodometry_bias(void) {
    gyro_bias_z = 0.0f;
    gyro_bias_samples = 0;
}

float mbot_get_gyro_bias(void) {
    return gyro_bias_z;
}

void mbot_calculate_gyrodometry(float vx, float vy, float wz, float dt, float gyro_z, float* x, float* y, float* theta) {
    // Online gyro bias estimate while the wheels are not moving
    const bool stationary = (fabsf(vx) < GYRODOM_STATIONARY_VEL) && (fabsf(wz) < GYRODOM_STATIONARY_WZ);
    if (stationary) {
        if (gyro_bias_samples < GYRODOM_BIAS_INIT_SAMPLES) {
            // running mean for the first samples
            gyro_bias_samples++;
            gyro_bias_z += (gyro_z - gyro_bias_z) / (float)gyro_bias_samples;
        } else {
            // then a slow low-pass filter to track temperature drift
            gyro_bias_z += GYRODOM_BIAS_ALPHA * (gyro_z - gyro_bias_z);
        }
    }

    const float gyro_corrected = gyro_z - gyro_bias_z;
    const float d_theta_odo  = wz * dt;
    const float d_theta_gyro = stationary ? 0.0f : gyro_corrected * dt;

    // Use the gyro when the two disagree (slip), otherwise trust the wheels
    float d_theta = d_theta_odo;
    if (fabsf(d_theta_gyro - d_theta_odo) > GYRODOM_THRESHOLD * dt) {
        d_theta = d_theta_gyro;
    }

    const float ds_x = vx * dt;
    const float ds_y = vy * dt;
    const float mid  = *theta + 0.5f * d_theta;

    *x += ds_x * cosf(mid) - ds_y * sinf(mid);
    *y += ds_x * sinf(mid) + ds_y * cosf(mid);
    *theta += d_theta;

    // Normalize theta to [-pi, pi]
    while (*theta > PI) *theta -= 2.0f * PI;
    while (*theta <= -PI) *theta += 2.0f * PI;
}
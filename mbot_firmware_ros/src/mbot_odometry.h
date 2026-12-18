#ifndef MBOT_ODOMETRY_H
#define MBOT_ODOMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

// Which estimate drives /odom and the odom->base_footprint TF.
//   1 : gyrodometry (wheel odometry + IMU gyro), chosen after comparing /odom vs /gyrodom
//   0 : plain wheel odometry (dead reckoning)
// /gyrodom always publishes the gyrodometry estimate for comparison.
#ifndef ODOM_USE_GYRODOMETRY
#define ODOM_USE_GYRODOMETRY 1
#endif

// Gyrodometry tuning
#define GYRODOM_THRESHOLD          0.03f   // [rad/s] gyro vs wheel yaw-rate disagreement => trust gyro
#define GYRODOM_STATIONARY_VEL     0.002f  // [m/s]   below this the robot is considered still
#define GYRODOM_STATIONARY_WZ      0.005f  // [rad/s]
#define GYRODOM_BIAS_INIT_SAMPLES  200     // samples averaged for the initial bias (2 s @ 100 Hz)
#define GYRODOM_BIAS_ALPHA         0.001f  // low-pass gain for the bias afterwards

/**
 * @brief Calculate odometry based on velocities
 * 
 * @param vx Forward velocity in m/s
 * @param vy Lateral velocity in m/s (always 0 for diff drive)
 * @param wz Angular velocity in rad/s
 * @param dt Time step in seconds
 * @param x Current x position (will be updated)
 * @param y Current y position (will be updated)
 * @param theta Current orientation (will be updated)
 */
void mbot_calculate_odometry(float vx, float vy, float wz, float dt, float* x, float* y, float* theta);

/**
 * @brief Calculate odometry based on velocities and gyro readings
 * 
 * @param vx Forward velocity in m/s
 * @param vy Lateral velocity in m/s (always 0 for diff drive)
 * @param wz Angular velocity in rad/s
 * @param dt Time step in seconds
 * @param gyro_z Gyro reading
 * @param x Current x position (will be updated)
 * @param y Current y position (will be updated)
 * @param theta Current orientation (will be updated)
 */
void mbot_calculate_gyrodometry(float vx, float vy, float wz, float dt, float gyro_z, float* x, float* y, float* theta);

/** @brief Reset the online gyro bias estimate */
void mbot_reset_gyrodometry_bias(void);

/** @brief Current gyro z bias estimate [rad/s] */
float mbot_get_gyro_bias(void);

#ifdef __cplusplus
}
#endif

#endif // MBOT_ODOMETRY_H 
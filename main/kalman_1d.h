#ifndef KALMAN_1D_H
#define KALMAN_1D_H

#include <stdbool.h>

/**
 * @brief 2-state 1D Kalman Filter for IMU roll estimation under vibration.
 *
 * State vector x = [ angle_deg, gyro_bias_dps ]^T
 * - Predict: integrates gyroscope rate (corrected by estimated bias)
 * - Update:  fuses accelerometer tilt measurement to reject drift while
 *            attenuating high-frequency rail joint vibration spikes.
 */
typedef struct {
    float q_angle;    /* Process noise variance for angle (deg^2 / s) */
    float q_bias;     /* Process noise variance for gyro bias ((deg/s)^2 / s) */
    float r_measure;  /* Measurement noise variance from accelerometer (deg^2) */

    float angle_deg;  /* Estimated roll angle (deg) */
    float bias_dps;   /* Estimated gyroscope bias (deg/s) */
    float rate_dps;   /* Unbiased angular rate (deg/s) */

    float p[2][2];    /* 2x2 error covariance matrix */
} kalman_1d_t;

/**
 * @brief Initialize Kalman filter with tuned railway-vibration noise parameters.
 */
void kalman_1d_init(kalman_1d_t *kf, float initial_angle_deg);

/**
 * @brief Override process/measurement noise covariances.
 */
void kalman_1d_set_tuning(kalman_1d_t *kf, float q_angle, float q_bias, float r_measure);

/**
 * @brief Run one predict + update step and return the filtered angle (deg).
 *
 * @param kf             Filter state handle
 * @param meas_angle_deg Raw accelerometer roll angle (deg)
 * @param gyro_rate_dps  Raw gyroscope roll rate (deg/s)
 * @param dt_sec         Time step in seconds (must be > 0)
 * @return Filtered roll angle in degrees
 */
float kalman_1d_update(kalman_1d_t *kf,
                       float meas_angle_deg,
                       float gyro_rate_dps,
                       float dt_sec);

#endif /* KALMAN_1D_H */

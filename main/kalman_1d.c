#include "kalman_1d.h"

#include <stddef.h>

/* Default tuning: high R_measure attenuates short rail-joint shock impulses */
#define KALMAN_DEFAULT_Q_ANGLE   0.001f
#define KALMAN_DEFAULT_Q_BIAS    0.003f
#define KALMAN_DEFAULT_R_MEASURE 0.08f

void kalman_1d_init(kalman_1d_t *kf, float initial_angle_deg)
{
    if (kf == NULL) {
        return;
    }

    kf->q_angle   = KALMAN_DEFAULT_Q_ANGLE;
    kf->q_bias    = KALMAN_DEFAULT_Q_BIAS;
    kf->r_measure = KALMAN_DEFAULT_R_MEASURE;

    kf->angle_deg = initial_angle_deg;
    kf->bias_dps  = 0.0f;
    kf->rate_dps  = 0.0f;

    kf->p[0][0] = 0.0f;
    kf->p[0][1] = 0.0f;
    kf->p[1][0] = 0.0f;
    kf->p[1][1] = 0.0f;
}

void kalman_1d_set_tuning(kalman_1d_t *kf, float q_angle, float q_bias, float r_measure)
{
    if (kf == NULL) {
        return;
    }
    kf->q_angle   = q_angle;
    kf->q_bias    = q_bias;
    kf->r_measure = r_measure;
}

float kalman_1d_update(kalman_1d_t *kf,
                       float meas_angle_deg,
                       float gyro_rate_dps,
                       float dt_sec)
{
    if ((kf == NULL) || (dt_sec <= 0.0f)) {
        return (kf != NULL) ? kf->angle_deg : 0.0f;
    }

    /* 1. Predict state: angle += dt * (gyro_rate - bias) */
    kf->rate_dps   = gyro_rate_dps - kf->bias_dps;
    kf->angle_deg += dt_sec * kf->rate_dps;

    /* 2. Predict error covariance: P = F*P*F^T + Q */
    kf->p[0][0] += dt_sec * (dt_sec * kf->p[1][1] - kf->p[0][1] - kf->p[1][0] + kf->q_angle);
    kf->p[0][1] -= dt_sec * kf->p[1][1];
    kf->p[1][0] -= dt_sec * kf->p[1][1];
    kf->p[1][1] += kf->q_bias * dt_sec;

    /* 3. Innovation covariance S = H*P*H^T + R */
    const float s = kf->p[0][0] + kf->r_measure;
    if (s <= 1e-9f) {
        return kf->angle_deg;
    }

    /* 4. Kalman gain K = P*H^T / S */
    const float k0 = kf->p[0][0] / s;
    const float k1 = kf->p[1][0] / s;

    /* 5. Update state with innovation y = z - H*x */
    const float y  = meas_angle_deg - kf->angle_deg;
    kf->angle_deg += k0 * y;
    kf->bias_dps  += k1 * y;

    /* 6. Update covariance P = (I - K*H)*P */
    const float p00_temp = kf->p[0][0];
    const float p01_temp = kf->p[0][1];

    kf->p[0][0] -= k0 * p00_temp;
    kf->p[0][1] -= k0 * p01_temp;
    kf->p[1][0] -= k1 * p00_temp;
    kf->p[1][1] -= k1 * p01_temp;

    return kf->angle_deg;
}

#ifndef MPU6050_H
#define MPU6050_H

#include "esp_err.h"
#include <stdint.h>

typedef struct {
    float ax_g;        /* Accelerometer X (g) */
    float ay_g;        /* Accelerometer Y (g) */
    float az_g;        /* Accelerometer Z (g) */
    float gx_dps;      /* Gyroscope X / roll rate (deg/s) */
    float gy_dps;      /* Gyroscope Y / pitch rate (deg/s) */
    float gz_dps;      /* Gyroscope Z / yaw rate (deg/s) */
    float temp_c;      /* Die temperature (C) */
} mpu6050_sample_t;

/**
 * @brief Register-level bring-up of MPU6050 over shared I2C bus:
 *        - Verifies WHO_AM_I (0x68)
 *        - Configures DLPF 42 Hz (vibration rejection), 100 Hz sample rate
 *        - Sets +/-4 g accel and +/-500 deg/s gyro full-scale ranges
 *        - Enables DATA_RDY hardware interrupt on INT pin
 */
esp_err_t mpu6050_init(void);

/**
 * @brief Read coherent 14-byte accel + temp + gyro burst from MPU6050.
 *        Thread-safe (acquires i2c_bus_lock internally).
 */
esp_err_t mpu6050_read_sample(mpu6050_sample_t *out);

/**
 * @brief Compute raw accelerometer roll angle in degrees: atan2(ay, az).
 */
float mpu6050_accel_roll_deg(const mpu6050_sample_t *sample);

#endif /* MPU6050_H */

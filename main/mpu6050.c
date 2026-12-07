#include "mpu6050.h"
#include "app_config.h"
#include "i2c_bus.h"

#include "esp_log.h"
#include <math.h>
#include <stddef.h>

static const char *TAG = "mpu6050";

/* MPU6050 Register Map (RM-MPU-6000A) */
#define MPU_REG_SMPLRT_DIV   0x19U
#define MPU_REG_CONFIG       0x1AU
#define MPU_REG_GYRO_CONFIG  0x1BU
#define MPU_REG_ACCEL_CONFIG 0x1CU
#define MPU_REG_INT_PIN_CFG  0x37U
#define MPU_REG_INT_ENABLE   0x38U
#define MPU_REG_ACCEL_XOUT_H 0x3BU
#define MPU_REG_PWR_MGMT_1   0x6BU
#define MPU_REG_WHO_AM_I     0x75U

#define MPU_WHO_AM_I_VAL     0x68U

/* Scale factors for +/-4 g and +/-500 deg/s */
#define MPU_ACCEL_LSB_PER_G   8192.0f
#define MPU_GYRO_LSB_PER_DPS  65.5f

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static i2c_master_dev_handle_t s_mpu_dev = NULL;

static esp_err_t mpu_write_reg_locked(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_mpu_dev, buf, sizeof(buf), I2C_XFER_TIMEOUT_MS);
}

static esp_err_t mpu_read_regs_locked(uint8_t start_reg, uint8_t *dst, size_t len)
{
    return i2c_master_transmit_receive(s_mpu_dev, &start_reg, 1U, dst, len, I2C_XFER_TIMEOUT_MS);
}

esp_err_t mpu6050_init(void)
{
    esp_err_t err = i2c_bus_add_device(MPU6050_I2C_ADDR, &s_mpu_dev);
    if (err != ESP_OK) {
        return err;
    }

    if (!i2c_bus_lock(I2C_MUTEX_TIMEOUT_MS)) {
        return ESP_ERR_TIMEOUT;
    }

    uint8_t who_am_i = 0U;
    err = mpu_read_regs_locked(MPU_REG_WHO_AM_I, &who_am_i, 1U);
    if ((err != ESP_OK) || (who_am_i != MPU_WHO_AM_I_VAL)) {
        ESP_LOGE(TAG, "WHO_AM_I mismatch: err=%s, got=0x%02X (expected 0x%02X)",
                 esp_err_to_name(err), who_am_i, MPU_WHO_AM_I_VAL);
        i2c_bus_unlock();
        return (err != ESP_OK) ? err : ESP_ERR_NOT_FOUND;
    }

    /* Wake device, select PLL with X-axis gyro clock reference */
    err  = mpu_write_reg_locked(MPU_REG_PWR_MGMT_1, 0x01U);
    /* DLPF_CFG = 3 -> 44 Hz accel / 42 Hz gyro bandwidth (rejects rail joint buzz) */
    err |= mpu_write_reg_locked(MPU_REG_CONFIG, 0x03U);
    /* Sample Rate = 1000 Hz / (1 + 9) = 100 Hz */
    err |= mpu_write_reg_locked(MPU_REG_SMPLRT_DIV, 0x09U);
    /* Gyro full-scale = +/-500 deg/s (FS_SEL = 1) */
    err |= mpu_write_reg_locked(MPU_REG_GYRO_CONFIG, 0x08U);
    /* Accel full-scale = +/-4 g (AFS_SEL = 1) for shock headroom */
    err |= mpu_write_reg_locked(MPU_REG_ACCEL_CONFIG, 0x08U);
    /* INT_RD_CLEAR = 1 (clear interrupt flag on any read) */
    err |= mpu_write_reg_locked(MPU_REG_INT_PIN_CFG, 0x10U);
    /* Enable DATA_RDY_EN interrupt */
    err |= mpu_write_reg_locked(MPU_REG_INT_ENABLE, 0x01U);

    i2c_bus_unlock();

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "MPU6050 ready (100 Hz, DLPF 42 Hz, +/-4g, +/-500 dps)");
    }
    return err;
}

esp_err_t mpu6050_read_sample(mpu6050_sample_t *out)
{
    if ((out == NULL) || (s_mpu_dev == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!i2c_bus_lock(I2C_MUTEX_TIMEOUT_MS)) {
        return ESP_ERR_TIMEOUT;
    }

    /* Coherent 14-byte burst read: ACCEL(6) + TEMP(2) + GYRO(6) */
    uint8_t raw[14] = {0};
    esp_err_t err = mpu_read_regs_locked(MPU_REG_ACCEL_XOUT_H, raw, sizeof(raw));
    if (err != ESP_OK) {
        (void)i2c_bus_recover();
        i2c_bus_unlock();
        return err;
    }
    i2c_bus_unlock();

    const int16_t ax_raw = (int16_t)((uint16_t)(raw[0] << 8U) | raw[1]);
    const int16_t ay_raw = (int16_t)((uint16_t)(raw[2] << 8U) | raw[3]);
    const int16_t az_raw = (int16_t)((uint16_t)(raw[4] << 8U) | raw[5]);
    const int16_t t_raw  = (int16_t)((uint16_t)(raw[6] << 8U) | raw[7]);
    const int16_t gx_raw = (int16_t)((uint16_t)(raw[8] << 8U) | raw[9]);
    const int16_t gy_raw = (int16_t)((uint16_t)(raw[10] << 8U) | raw[11]);
    const int16_t gz_raw = (int16_t)((uint16_t)(raw[12] << 8U) | raw[13]);

    out->ax_g   = (float)ax_raw / MPU_ACCEL_LSB_PER_G;
    out->ay_g   = (float)ay_raw / MPU_ACCEL_LSB_PER_G;
    out->az_g   = (float)az_raw / MPU_ACCEL_LSB_PER_G;
    out->temp_c = ((float)t_raw / 340.0f) + 36.53f;
    out->gx_dps = (float)gx_raw / MPU_GYRO_LSB_PER_DPS;
    out->gy_dps = (float)gy_raw / MPU_GYRO_LSB_PER_DPS;
    out->gz_dps = (float)gz_raw / MPU_GYRO_LSB_PER_DPS;

    return ESP_OK;
}

float mpu6050_accel_roll_deg(const mpu6050_sample_t *sample)
{
    if (sample == NULL) {
        return 0.0f;
    }
    return atan2f(sample->ay_g, sample->az_g) * (float)(180.0 / M_PI);
}

#include "ads1115.h"
#include "app_config.h"
#include "i2c_bus.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ads1115";

/* ADS1115 Register Addresses */
#define ADS_REG_CONVERSION   0x00U
#define ADS_REG_CONFIG       0x01U

/* Config bitfields (TI SBAS444D) */
#define ADS_OS_START_SINGLE  0x8000U  /* Bit 15: Start single conversion / Ready status */
#define ADS_MUX_AIN0_GND     0x4000U  /* Bits 14:12: 100=AIN0, 101=AIN1, 110=AIN2, 111=AIN3 */
#define ADS_PGA_4_096V       0x0200U  /* Bits 11:9:  001 = +/-4.096 V FSR (0.125 mV/LSB) */
#define ADS_MODE_SINGLESHOT  0x0100U  /* Bit 8:      1 = Power-down single-shot mode */
#define ADS_DR_128SPS        0x0080U  /* Bits 7:5:   100 = 128 SPS (~7.8 ms conversion) */
#define ADS_COMP_DISABLE     0x0003U  /* Bits 1:0:   11  = Disable comparator */

#define ADS_LSB_VOLTS_4096   0.000125f
#define ADS_CONV_TIMEOUT_US  25000LL  /* 25 ms bounded timeout (> 3x 7.8 ms conv time) */

static i2c_master_dev_handle_t s_ads_dev = NULL;

esp_err_t ads1115_init(void)
{
    esp_err_t err = i2c_bus_add_device(ADS1115_I2C_ADDR, &s_ads_dev);
    if (err != ESP_OK) {
        return err;
    }

    /* Probe device by reading config register */
    if (!i2c_bus_lock(I2C_MUTEX_TIMEOUT_MS)) {
        return ESP_ERR_TIMEOUT;
    }

    const uint8_t reg = ADS_REG_CONFIG;
    uint8_t cfg[2] = {0};
    err = i2c_master_transmit_receive(s_ads_dev, &reg, 1U, cfg, sizeof(cfg), I2C_XFER_TIMEOUT_MS);
    i2c_bus_unlock();

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ADS1115 ready (0x%02X, single-shot +/-4.096 V, 0.125 mV/LSB)",
                 ADS1115_I2C_ADDR);
    } else {
        ESP_LOGE(TAG, "ADS1115 probe failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t ads1115_read_single_ended_volts(uint8_t channel, float *out_volts)
{
    if ((channel > 3U) || (out_volts == NULL) || (s_ads_dev == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint16_t mux = (uint16_t)(ADS_MUX_AIN0_GND + ((uint16_t)channel << 12U));
    const uint16_t cfg = (uint16_t)(ADS_OS_START_SINGLE | mux | ADS_PGA_4_096V |
                                    ADS_MODE_SINGLESHOT | ADS_DR_128SPS | ADS_COMP_DISABLE);

    const uint8_t start_cmd[3] = {
        ADS_REG_CONFIG,
        (uint8_t)(cfg >> 8U),
        (uint8_t)(cfg & 0xFFU),
    };

    /* Trigger conversion */
    if (!i2c_bus_lock(I2C_MUTEX_TIMEOUT_MS)) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit(s_ads_dev, start_cmd, sizeof(start_cmd), I2C_XFER_TIMEOUT_MS);
    i2c_bus_unlock();
    if (err != ESP_OK) {
        return err;
    }

    /* Yield CPU while waiting for OS bit (bit 15) == 1 so IMU task keeps running at 100 Hz */
    const int64_t t_start = esp_timer_get_time();
    bool ready = false;
    while ((esp_timer_get_time() - t_start) < ADS_CONV_TIMEOUT_US) {
        vTaskDelay(pdMS_TO_TICKS(2));

        if (!i2c_bus_lock(I2C_MUTEX_TIMEOUT_MS)) {
            return ESP_ERR_TIMEOUT;
        }
        const uint8_t reg = ADS_REG_CONFIG;
        uint8_t status_bytes[2] = {0};
        err = i2c_master_transmit_receive(s_ads_dev, &reg, 1U, status_bytes, 2U, I2C_XFER_TIMEOUT_MS);
        i2c_bus_unlock();

        if (err != ESP_OK) {
            return err;
        }
        if ((status_bytes[0] & 0x80U) != 0U) {
            ready = true;
            break;
        }
    }

    if (!ready) {
        ESP_LOGW(TAG, "ADS1115 conversion timeout on AIN%u", (unsigned int)channel);
        return ESP_ERR_TIMEOUT;
    }

    /* Read 16-bit signed conversion result (device returns automatically to power-down) */
    if (!i2c_bus_lock(I2C_MUTEX_TIMEOUT_MS)) {
        return ESP_ERR_TIMEOUT;
    }
    const uint8_t conv_reg = ADS_REG_CONVERSION;
    uint8_t raw[2] = {0};
    err = i2c_master_transmit_receive(s_ads_dev, &conv_reg, 1U, raw, 2U, I2C_XFER_TIMEOUT_MS);
    i2c_bus_unlock();
    if (err != ESP_OK) {
        return err;
    }

    const int16_t raw_counts = (int16_t)((uint16_t)(raw[0] << 8U) | raw[1]);
    *out_volts = (float)raw_counts * ADS_LSB_VOLTS_4096;
    return ESP_OK;
}

esp_err_t ads1115_read_averaged_volts(uint8_t channel, uint8_t num_samples, float *out_volts)
{
    if ((num_samples == 0U) || (out_volts == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }

    float sum_v = 0.0f;
    for (uint8_t i = 0; i < num_samples; i++) {
        float v = 0.0f;
        esp_err_t err = ads1115_read_single_ended_volts(channel, &v);
        if (err != ESP_OK) {
            return err;
        }
        sum_v += v;
    }

    *out_volts = sum_v / (float)num_samples;
    return ESP_OK;
}

#ifndef ADS1115_H
#define ADS1115_H

#include "esp_err.h"
#include <stdint.h>

/**
 * @brief Register ADS1115 on the shared I2C bus (default 0x48).
 *        Operates in single-shot power-down mode (0.5 uA idle between 500 m samples).
 */
esp_err_t ads1115_init(void);

/**
 * @brief Trigger a single-shot conversion on single-ended channel (0..3)
 *        with PGA = +/-4.096 V (0.125 mV/LSB, 15-bit positive span).
 *        Yields FreeRTOS CPU while waiting for conversion-ready bit with timeout.
 */
esp_err_t ads1115_read_single_ended_volts(uint8_t channel, float *out_volts);

/**
 * @brief Average N single-shot readings to reject rail-induced electrical noise.
 */
esp_err_t ads1115_read_averaged_volts(uint8_t channel, uint8_t num_samples, float *out_volts);

#endif /* ADS1115_H */

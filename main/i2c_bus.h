#ifndef I2C_BUS_H
#define I2C_BUS_H

#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Initialize shared I2C master bus (400 kHz) and static FreeRTOS mutex.
 */
esp_err_t i2c_bus_init(void);

/**
 * @brief Register an I2C slave device on the shared bus.
 */
esp_err_t i2c_bus_add_device(uint16_t dev_addr, i2c_master_dev_handle_t *out_handle);

/**
 * @brief Acquire the priority-inheritance I2C bus mutex.
 */
bool i2c_bus_lock(uint32_t timeout_ms);

/**
 * @brief Release the I2C bus mutex.
 */
void i2c_bus_unlock(void);

/**
 * @brief Trigger bus recovery (resets stuck SDA/SCL slave after rail vibration glitch).
 *        Caller must hold i2c_bus_lock().
 */
esp_err_t i2c_bus_recover(void);

#endif /* I2C_BUS_H */

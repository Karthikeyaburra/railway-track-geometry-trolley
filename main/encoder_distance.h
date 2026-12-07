#ifndef ENCODER_DISTANCE_H
#define ENCODER_DISTANCE_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdint.h>

/**
 * @brief Initialize ESP32 hardware PCNT (Pulse Counter) in 4x quadrature mode
 *        with hardware glitch filtering and a watchpoint ISR that wakes
 *        @p notify_task every @p checkpoint_m meters (e.g., 500 m).
 *
 * Zero CPU overhead while rolling; immune to Wi-Fi blocking stalls.
 */
esp_err_t encoder_distance_init(TaskHandle_t notify_task, uint32_t checkpoint_m);

/**
 * @brief Return total traveled distance in meters (safe from any task).
 */
uint32_t encoder_distance_get_chainage_m(void);

#endif /* ENCODER_DISTANCE_H */

#ifndef FIREBASE_UPLOADER_H
#define FIREBASE_UPLOADER_H

#include "esp_err.h"
#include "track_geometry.h"
#include <stdbool.h>

/**
 * @brief Initialize Wi-Fi Station mode (with WIFI_PS_MIN_MODEM low-power sleep)
 *        when CONFIG_TROLLEY_WIFI_ENABLED is set; otherwise runs in UART-demo mode.
 */
esp_err_t firebase_uploader_init(void);

/**
 * @brief Return true if Wi-Fi is associated and holds an IP address.
 */
bool firebase_uploader_is_online(void);

/**
 * @brief Upload a single verified track_sample_t as one batched JSON POST/PUT
 *        to Firebase RTDB (/track_geometry/cp_<chainage_m>.json).
 *        In offline/demo mode, prints the exact JSON payload without blocking Core 1.
 */
esp_err_t firebase_uploader_send(const track_sample_t *sample);

#endif /* FIREBASE_UPLOADER_H */

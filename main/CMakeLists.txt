idf_component_register(
    SRCS
        "main.c"
        "kalman_1d.c"
        "track_geometry.c"
        "i2c_bus.c"
        "mpu6050.c"
        "ads1115.c"
        "encoder_distance.c"
        "firebase_uploader.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_wifi
        esp_event
        esp_netif
        esp_http_client
        esp_timer
        nvs_flash
        mbedtls
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -Wshadow)

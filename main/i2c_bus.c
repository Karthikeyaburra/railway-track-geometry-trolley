#include "i2c_bus.h"
#include "app_config.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "i2c_bus";

static i2c_master_bus_handle_t s_bus_handle = NULL;
static StaticSemaphore_t       s_i2c_mutex_buf;
static SemaphoreHandle_t       s_i2c_mutex = NULL;

esp_err_t i2c_bus_init(void)
{
    if (s_bus_handle != NULL) {
        return ESP_OK;
    }

    s_i2c_mutex = xSemaphoreCreateMutexStatic(&s_i2c_mutex_buf);
    if (s_i2c_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "I2C0 initialized (SDA=%d, SCL=%d, %u Hz)",
             PIN_I2C_SDA, PIN_I2C_SCL, (unsigned int)I2C_BUS_FREQ_HZ);
    return ESP_OK;
}

esp_err_t i2c_bus_add_device(uint16_t dev_addr, i2c_master_dev_handle_t *out_handle)
{
    if ((s_bus_handle == NULL) || (out_handle == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = dev_addr,
        .scl_speed_hz    = I2C_BUS_FREQ_HZ,
    };

    return i2c_master_bus_add_device(s_bus_handle, &dev_cfg, out_handle);
}

bool i2c_bus_lock(uint32_t timeout_ms)
{
    if (s_i2c_mutex == NULL) {
        return false;
    }
    return (xSemaphoreTake(s_i2c_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE);
}

void i2c_bus_unlock(void)
{
    if (s_i2c_mutex != NULL) {
        (void)xSemaphoreGive(s_i2c_mutex);
    }
}

esp_err_t i2c_bus_recover(void)
{
    if (s_bus_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGW(TAG, "Triggering I2C bus recovery reset");
    return i2c_master_bus_reset(s_bus_handle);
}

#include "firebase_uploader.h"

#include "esp_log.h"
#include "sdkconfig.h"
#include <stdio.h>
#include <string.h>

#if CONFIG_TROLLEY_WIFI_ENABLED
#include "esp_crt_bundle.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "nvs_flash.h"
#endif

static const char *TAG = "uploader";

#if CONFIG_TROLLEY_WIFI_ENABLED

#define WIFI_CONNECTED_BIT BIT0

static EventGroupHandle_t s_wifi_events = NULL;
static StaticEventGroup_t s_wifi_events_buf;
static volatile bool      s_wifi_online = false;

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)arg;
    (void)event_data;

    if ((event_base == WIFI_EVENT) && (event_id == WIFI_EVENT_STA_START)) {
        (void)esp_wifi_connect();
    } else if ((event_base == WIFI_EVENT) && (event_id == WIFI_EVENT_STA_DISCONNECTED)) {
        s_wifi_online = false;
        xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT);
        /* Non-blocking background reconnect — Core 1 sensing is unaffected */
        (void)esp_wifi_connect();
    } else if ((event_base == IP_EVENT) && (event_id == IP_EVENT_STA_GOT_IP)) {
        s_wifi_online = true;
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
        ESP_LOGI(TAG, "Wi-Fi connected & IP acquired (Modem-Sleep active)");
    }
}

esp_err_t firebase_uploader_init(void)
{
    esp_err_t err = nvs_flash_init();
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    s_wifi_events = xEventGroupCreateStatic(&s_wifi_events_buf);
    if (s_wifi_events == NULL) {
        return ESP_ERR_NO_MEM;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    (void)esp_netif_create_default_wifi_sta();

    const wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_cfg;
    memset(&wifi_cfg, 0, sizeof(wifi_cfg));
    strncpy((char *)wifi_cfg.sta.ssid, CONFIG_TROLLEY_WIFI_SSID, sizeof(wifi_cfg.sta.ssid) - 1U);
    strncpy((char *)wifi_cfg.sta.password, CONFIG_TROLLEY_WIFI_PASSWORD,
            sizeof(wifi_cfg.sta.password) - 1U);
    wifi_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* Enable 802.11 Modem-Sleep between 500 m checkpoint bursts to save battery */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_MIN_MODEM));

    ESP_LOGI(TAG, "Wi-Fi STA started (SSID=%s, PS=MIN_MODEM)", CONFIG_TROLLEY_WIFI_SSID);
    return ESP_OK;
}

bool firebase_uploader_is_online(void)
{
    return s_wifi_online;
}

esp_err_t firebase_uploader_send(const track_sample_t *sample)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!track_sample_verify(sample)) {
        ESP_LOGE(TAG, "CRC16 verification failed on seq=%lu — dropping corrupt packet",
                 (unsigned long)sample->seq_num);
        return ESP_ERR_INVALID_CRC;
    }

    char json_buf[256];
    const int json_len = track_sample_to_json(sample, json_buf, sizeof(json_buf));
    if (json_len < 0) {
        return ESP_ERR_NO_MEM;
    }

    if (!s_wifi_online) {
        ESP_LOGW(TAG, "Offline — deferring seq=%lu (%lu m)",
                 (unsigned long)sample->seq_num, (unsigned long)sample->chainage_m);
        return ESP_ERR_INVALID_STATE;
    }

    char url[256];
    if (strlen(CONFIG_TROLLEY_FIREBASE_AUTH_TOKEN) > 0U) {
        snprintf(url, sizeof(url), "%s/track_geometry/cp_%lu.json?auth=%s",
                 CONFIG_TROLLEY_FIREBASE_URL,
                 (unsigned long)sample->chainage_m,
                 CONFIG_TROLLEY_FIREBASE_AUTH_TOKEN);
    } else {
        snprintf(url, sizeof(url), "%s/track_geometry/cp_%lu.json",
                 CONFIG_TROLLEY_FIREBASE_URL,
                 (unsigned long)sample->chainage_m);
    }

    const esp_http_client_config_t http_cfg = {
        .url               = url,
        .method            = HTTP_METHOD_PUT,
        .timeout_ms        = 3000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (client == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_post_field(client, json_buf, json_len);

    esp_err_t err = esp_http_client_perform(client);
    const int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if ((err == ESP_OK) && (status >= 200) && (status < 300)) {
        ESP_LOGI(TAG, "Firebase PUT OK (HTTP %d): %s", status, json_buf);
        return ESP_OK;
    }

    ESP_LOGW(TAG, "Firebase PUT failed (err=%s, HTTP %d)", esp_err_to_name(err), status);
    return (err != ESP_OK) ? err : ESP_FAIL;
}

#else /* UART bench/interview demo mode (no Wi-Fi required) */

esp_err_t firebase_uploader_init(void)
{
    ESP_LOGI(TAG, "Uploader initialized in UART Demo Mode (enable CONFIG_TROLLEY_WIFI_ENABLED for Firebase)");
    return ESP_OK;
}

bool firebase_uploader_is_online(void)
{
    return true;
}

esp_err_t firebase_uploader_send(const track_sample_t *sample)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!track_sample_verify(sample)) {
        ESP_LOGE(TAG, "CRC16 verification failed on seq=%lu", (unsigned long)sample->seq_num);
        return ESP_ERR_INVALID_CRC;
    }

    char json_buf[256];
    if (track_sample_to_json(sample, json_buf, sizeof(json_buf)) < 0) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "[TELEMETRY -> FIREBASE] %s", json_buf);
    return ESP_OK;
}

#endif /* CONFIG_TROLLEY_WIFI_ENABLED */

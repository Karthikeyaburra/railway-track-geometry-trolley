#include "encoder_distance.h"
#include "app_config.h"

#include "driver/pulse_cnt.h"
#include "esp_attr.h"
#include "esp_log.h"
#include <math.h>

static const char *TAG = "encoder_pcnt";

/*
 * PCNT is a signed 16-bit hardware counter (-32768..+32767).
 * We fire a watchpoint every 1 meter of wheel travel (counts_per_meter),
 * reset/accumulate in IRAM ISR, and notify the geometry task every checkpoint_m
 * (e.g., 500 m) without ever overflowing the 16-bit counter!
 */
static pcnt_unit_handle_t s_pcnt_unit     = NULL;
static TaskHandle_t       s_notify_task   = NULL;
static volatile uint32_t  s_total_meters  = 0U;
static volatile uint32_t  s_meters_accum  = 0U;
static uint32_t           s_checkpoint_m  = 500U;

static bool IRAM_ATTR pcnt_on_reach_isr(pcnt_unit_handle_t unit,
                                        const pcnt_watch_event_data_t *edata,
                                        void *user_ctx)
{
    (void)unit;
    (void)user_ctx;

    BaseType_t hp_task_woken = pdFALSE;

    if (edata->watch_point_value > 0) {
        s_total_meters++;
        s_meters_accum++;

        if ((s_meters_accum >= s_checkpoint_m) && (s_notify_task != NULL)) {
            s_meters_accum = 0U;
            vTaskNotifyGiveFromISR(s_notify_task, &hp_task_woken);
        }
    } else if (edata->watch_point_value < 0) {
        if (s_total_meters > 0U) {
            s_total_meters--;
        }
        if (s_meters_accum > 0U) {
            s_meters_accum--;
        }
    }

    return (hp_task_woken == pdTRUE);
}

esp_err_t encoder_distance_init(TaskHandle_t notify_task, uint32_t checkpoint_m)
{
    if ((notify_task == NULL) || (checkpoint_m == 0U)) {
        return ESP_ERR_INVALID_ARG;
    }

    s_notify_task  = notify_task;
    s_checkpoint_m = checkpoint_m;
    s_total_meters = 0U;
    s_meters_accum = 0U;

    const int counts_per_meter =
        (int)lroundf((float)ENCODER_COUNTS_PER_REV / WHEEL_CIRCUMFERENCE_M);

    const pcnt_unit_config_t unit_cfg = {
        .high_limit = counts_per_meter,
        .low_limit  = -counts_per_meter,
    };
    esp_err_t err = pcnt_new_unit(&unit_cfg, &s_pcnt_unit);
    if (err != ESP_OK) {
        return err;
    }

    /* Hardware glitch filter suppresses mechanical contact bounce / rail EMI */
    const pcnt_glitch_filter_config_t filter_cfg = {
        .max_glitch_ns = ENCODER_GLITCH_NS,
    };
    err = pcnt_unit_set_glitch_filter(s_pcnt_unit, &filter_cfg);
    if (err != ESP_OK) {
        return err;
    }

    /* 4x Quadrature Channel A & Channel B */
    const pcnt_chan_config_t chan_a_cfg = {
        .edge_gpio_num  = PIN_ENC_CH_A,
        .level_gpio_num = PIN_ENC_CH_B,
    };
    pcnt_channel_handle_t chan_a = NULL;
    err = pcnt_new_channel(s_pcnt_unit, &chan_a_cfg, &chan_a);
    if (err != ESP_OK) {
        return err;
    }

    const pcnt_chan_config_t chan_b_cfg = {
        .edge_gpio_num  = PIN_ENC_CH_B,
        .level_gpio_num = PIN_ENC_CH_A,
    };
    pcnt_channel_handle_t chan_b = NULL;
    err = pcnt_new_channel(s_pcnt_unit, &chan_b_cfg, &chan_b);
    if (err != ESP_OK) {
        return err;
    }

    err = pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    if (err != ESP_OK) {
        return err;
    }
    err = pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    if (err != ESP_OK) {
        return err;
    }
    err = pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                       PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    if (err != ESP_OK) {
        return err;
    }
    err = pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    if (err != ESP_OK) {
        return err;
    }

    /* Watchpoints fire & auto-clear at +1.0 m (forward) and -1.0 m (reverse) */
    err = pcnt_unit_add_watch_point(s_pcnt_unit, counts_per_meter);
    if (err != ESP_OK) {
        return err;
    }
    err = pcnt_unit_add_watch_point(s_pcnt_unit, -counts_per_meter);
    if (err != ESP_OK) {
        return err;
    }

    const pcnt_event_callbacks_t cbs = {
        .on_reach = pcnt_on_reach_isr,
    };
    err = pcnt_unit_register_event_callbacks(s_pcnt_unit, &cbs, NULL);
    if (err != ESP_OK) {
        return err;
    }

    err = pcnt_unit_enable(s_pcnt_unit);
    if (err != ESP_OK) {
        return err;
    }
    err = pcnt_unit_clear_count(s_pcnt_unit);
    if (err != ESP_OK) {
        return err;
    }
    err = pcnt_unit_start(s_pcnt_unit);
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "Hardware PCNT quadrature ready (A=%d, B=%d, %d counts/m, checkpoint=%lu m)",
             PIN_ENC_CH_A, PIN_ENC_CH_B, counts_per_meter, (unsigned long)checkpoint_m);
    return ESP_OK;
}

uint32_t encoder_distance_get_chainage_m(void)
{
    return s_total_meters;
}

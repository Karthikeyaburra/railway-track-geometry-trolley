#include "ads1115.h"
#include "app_config.h"
#include "encoder_distance.h"
#include "firebase_uploader.h"
#include "i2c_bus.h"
#include "kalman_1d.h"
#include "mpu6050.h"
#include "track_geometry.h"

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static const char *TAG = "trolley_main";

/* ===================== Static FreeRTOS Objects (Zero Heap Malloc) ===================== */
static StaticTask_t s_imu_tcb;
static StackType_t  s_imu_stack[TASK_IMU_STACK_WORDS];
static TaskHandle_t s_imu_task_handle = NULL;

static StaticTask_t s_geom_tcb;
static StackType_t  s_geom_stack[TASK_GEOM_STACK_WORDS];
static TaskHandle_t s_geom_task_handle = NULL;

static StaticTask_t s_upload_tcb;
static StackType_t  s_upload_stack[TASK_UPLOAD_STACK_WORDS];
static TaskHandle_t s_upload_task_handle = NULL;

static StaticTask_t s_health_tcb;
static StackType_t  s_health_stack[TASK_HEALTH_STACK_WORDS];
static TaskHandle_t s_health_task_handle = NULL;

static StaticQueue_t s_telemetry_queue_ctrl;
static uint8_t       s_telemetry_queue_storage[TELEMETRY_QUEUE_LEN * sizeof(track_sample_t)];
static QueueHandle_t s_telemetry_queue = NULL;

/* ===================== Shared State Protected by Spinlock ===================== */
static portMUX_TYPE s_imu_state_mux = portMUX_INITIALIZER_UNLOCKED;
static float        s_filtered_roll_deg = 0.0f;
static bool         s_imu_healthy       = false;
static uint32_t     s_imu_max_exec_us   = 0U;
static uint32_t     s_queue_drops       = 0U;
static uint32_t     s_upload_ok_count   = 0U;
static uint32_t     s_upload_err_count  = 0U;

/* ===================== IRAM_ATTR Hardware Interrupt for MPU6050 ===================== */
#if !CONFIG_TROLLEY_DEMO_SIM_MODE
static void IRAM_ATTR mpu_drdy_isr(void *arg)
{
    (void)arg;
    BaseType_t hp_woken = pdFALSE;
    if (s_imu_task_handle != NULL) {
        vTaskNotifyGiveFromISR(s_imu_task_handle, &hp_woken);
    }
    if (hp_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}
#endif

/* ===================== Core 1: 100 Hz IMU + Kalman Filter Task ===================== */
static void imu_kalman_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    kalman_1d_t roll_kf;
    kalman_1d_init(&roll_kf, 0.0f);

    int64_t last_ts_us = esp_timer_get_time();

#if CONFIG_TROLLEY_DEMO_SIM_MODE
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t   sim_step  = 0U;
    ESP_LOGI(TAG, "ImuTask started in DEMO_SIM_MODE (Core %d, 100 Hz Kalman)", xPortGetCoreID());
#else
    ESP_LOGI(TAG, "ImuTask started on real MPU6050 (Core %d, DRDY ISR driven)", xPortGetCoreID());
#endif

    for (;;) {
#if CONFIG_TROLLEY_DEMO_SIM_MODE
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(IMU_SAMPLE_PERIOD_MS));
        const int64_t now_us = esp_timer_get_time();
        const float   dt_sec = (float)(now_us - last_ts_us) * 1e-6f;
        last_ts_us = now_us;

        /*
         * Synthetic railway track profile:
         * - Smooth banked curve swinging between 0 deg and +4.5 deg (cant ~131 mm)
         * - Periodic +/-2.5 deg rail-joint shock impulses on accelerometer only
         *   to demonstrate Kalman filter vibration rejection!
         */
        const float t_sec         = (float)sim_step * 0.01f;
        const float true_roll_deg = 2.25f * (1.0f - cosf(0.15f * t_sec));
        const float true_rate_dps = 2.25f * 0.15f * sinf(0.15f * t_sec);
        const float rail_shock    = ((sim_step % 40U) == 0U) ? 2.5f : 0.0f;
        const float meas_roll_deg = true_roll_deg + rail_shock;
        const float gyro_rate_dps = true_rate_dps + 0.35f; /* Simulated 0.35 dps gyro bias */

        const float est_roll = kalman_1d_update(&roll_kf, meas_roll_deg, gyro_rate_dps, dt_sec);
        const uint32_t exec_us = (uint32_t)(esp_timer_get_time() - now_us);

        taskENTER_CRITICAL(&s_imu_state_mux);
        s_filtered_roll_deg = est_roll;
        s_imu_healthy       = true;
        if (exec_us > s_imu_max_exec_us) {
            s_imu_max_exec_us = exec_us;
        }
        taskEXIT_CRITICAL(&s_imu_state_mux);

        /* Trigger a simulated 500 m checkpoint every 3.0 seconds (300 IMU ticks) */
        sim_step++;
        if ((sim_step % 300U) == 0U && (s_geom_task_handle != NULL)) {
            xTaskNotifyGive(s_geom_task_handle);
        }
#else
        /* Wait for MPU6050 DRDY ISR (25 ms fallback timeout prevents stalling WDT on fault) */
        const uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(25));
        const int64_t  now_us   = esp_timer_get_time();
        const float    dt_sec   = (float)(now_us - last_ts_us) * 1e-6f;
        last_ts_us = now_us;

        mpu6050_sample_t sample;
        esp_err_t err = mpu6050_read_sample(&sample);
        if (err == ESP_OK) {
            const float accel_roll = mpu6050_accel_roll_deg(&sample);
            const float est_roll   = kalman_1d_update(&roll_kf, accel_roll, sample.gx_dps, dt_sec);
            const uint32_t exec_us = (uint32_t)(esp_timer_get_time() - now_us);

            taskENTER_CRITICAL(&s_imu_state_mux);
            s_filtered_roll_deg = est_roll;
            s_imu_healthy       = true;
            if (exec_us > s_imu_max_exec_us) {
                s_imu_max_exec_us = exec_us;
            }
            taskEXIT_CRITICAL(&s_imu_state_mux);
        } else {
            (void)notified;
            taskENTER_CRITICAL(&s_imu_state_mux);
            s_imu_healthy = false;
            taskEXIT_CRITICAL(&s_imu_state_mux);
            ESP_LOGW(TAG, "MPU6050 read error: %s", esp_err_to_name(err));
        }
#endif
        (void)esp_task_wdt_reset();
    }
}

/* ===================== Core 1: Event-Driven 500 m Track Geometry Task ===================== */
static void geometry_sample_task(void *arg)
{
    (void)arg;
    uint32_t seq_num = 0U;

#if CONFIG_TROLLEY_DEMO_SIM_MODE
    uint32_t sim_chainage_m = 0U;
#endif

    ESP_LOGI(TAG, "GeometrySampleTask waiting for %d m encoder checkpoints (Core %d)",
             CONFIG_TROLLEY_CHECKPOINT_METERS, xPortGetCoreID());

    for (;;) {
        /* Sleep with 0% CPU until PCNT hardware watchpoint (or demo timer) fires */
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        seq_num++;
        track_sample_t rec;
        memset(&rec, 0, sizeof(rec));
        rec.seq_num      = seq_num;
        rec.timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000LL);

        /* Snapshot Kalman-filtered roll atomically */
        float roll_deg = 0.0f;
        bool  imu_ok   = false;
        taskENTER_CRITICAL(&s_imu_state_mux);
        roll_deg = s_filtered_roll_deg;
        imu_ok   = s_imu_healthy;
        taskEXIT_CRITICAL(&s_imu_state_mux);

        if (!imu_ok) {
            rec.flags |= TRACK_FLAG_IMU_FAULT;
        }

        float ktr_v = 0.0f;
#if CONFIG_TROLLEY_DEMO_SIM_MODE
        sim_chainage_m += (uint32_t)CONFIG_TROLLEY_CHECKPOINT_METERS;
        rec.chainage_m  = sim_chainage_m;
        rec.flags      |= TRACK_FLAG_SIMULATED;

        /* Nominal 2.0 V (mid-stroke) -> 1676 mm; inject a gauge-widening anomaly on checkpoint #4 */
        ktr_v = (seq_num == 4U) ? 3.84f : 2.00f;
#else
        rec.chainage_m = encoder_distance_get_chainage_m();
        esp_err_t adc_err = ads1115_read_averaged_volts(KTR_ADS_CHANNEL, KTR_NUM_SAMPLES, &ktr_v);
        if (adc_err != ESP_OK) {
            rec.flags |= TRACK_FLAG_ADC_FAULT;
            ESP_LOGW(TAG, "ADS1115 read error at %lu m: %s",
                     (unsigned long)rec.chainage_m, esp_err_to_name(adc_err));
        }
#endif

        rec.ktr_voltage_v   = ktr_v;
        rec.ktr_distance_mm = track_ktr_voltage_to_distance_mm(ktr_v);
        rec.gauge_mm        = track_compute_gauge_mm(rec.ktr_distance_mm);
        rec.roll_deg        = roll_deg;
        rec.cant_mm         = track_compute_cant_mm(rec.gauge_mm, rec.roll_deg);
        rec.flags          |= track_evaluate_alerts(rec.gauge_mm, rec.cant_mm);

        track_sample_finalize(&rec);

        /* Non-blocking enqueue: never stall Core 1 if Wi-Fi is temporarily offline */
        if (xQueueSend(s_telemetry_queue, &rec, 0) != pdTRUE) {
            /* Queue full (offline > 16 km): drop oldest sample to preserve freshest data */
            track_sample_t dropped;
            (void)xQueueReceive(s_telemetry_queue, &dropped, 0);
            (void)xQueueSend(s_telemetry_queue, &rec, 0);
            s_queue_drops++;
            ESP_LOGW(TAG, "Telemetry queue full — rotated oldest checkpoint");
        }
    }
}

/* ===================== Core 0: Decoupled Firebase Upload Task ===================== */
static void cloud_upload_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "CloudUploadTask started (Core %d)", xPortGetCoreID());

    track_sample_t pending;
    for (;;) {
        if (xQueueReceive(s_telemetry_queue, &pending, portMAX_DELAY) == pdTRUE) {
            if (firebase_uploader_send(&pending) == ESP_OK) {
                s_upload_ok_count++;
            } else {
                s_upload_err_count++;
                /* Re-queue at front on transient offline error and back off 2 s */
                if (xQueueSendToFront(s_telemetry_queue, &pending, 0) != pdTRUE) {
                    s_queue_drops++;
                }
                vTaskDelay(pdMS_TO_TICKS(2000));
            }
        }
    }
}

/* ===================== Core 0: Watchdog & RTOS Diagnostics Task ===================== */
static void health_monitor_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(HEALTH_REPORT_PERIOD_MS));

        uint32_t imu_wcet_us = 0U;
        float    roll_now    = 0.0f;
        taskENTER_CRITICAL(&s_imu_state_mux);
        imu_wcet_us = s_imu_max_exec_us;
        roll_now    = s_filtered_roll_deg;
        taskEXIT_CRITICAL(&s_imu_state_mux);

        ESP_LOGI(TAG,
                 "[RTOS HEALTH] roll=%.2f deg | IMU_WCET=%lu us | Q_depth=%u/%u | "
                 "tx_ok=%lu tx_err=%lu drops=%lu | HWM(words): imu=%u geom=%u up=%u hlth=%u",
                 (double)roll_now,
                 (unsigned long)imu_wcet_us,
                 (unsigned int)uxQueueMessagesWaiting(s_telemetry_queue),
                 (unsigned int)TELEMETRY_QUEUE_LEN,
                 (unsigned long)s_upload_ok_count,
                 (unsigned long)s_upload_err_count,
                 (unsigned long)s_queue_drops,
                 (unsigned int)uxTaskGetStackHighWaterMark(s_imu_task_handle),
                 (unsigned int)uxTaskGetStackHighWaterMark(s_geom_task_handle),
                 (unsigned int)uxTaskGetStackHighWaterMark(s_upload_task_handle),
                 (unsigned int)uxTaskGetStackHighWaterMark(s_health_task_handle));

        (void)esp_task_wdt_reset();
    }
}

/* ===================== Application Entry Point ===================== */
void app_main(void)
{
    ESP_LOGI(TAG, "=== Indian Railways Track Geometry Trolley (ESP-IDF + FreeRTOS) ===");

    /* 1. Static telemetry queue (zero dynamic heap allocation) */
    s_telemetry_queue = xQueueCreateStatic(
        TELEMETRY_QUEUE_LEN,
        sizeof(track_sample_t),
        s_telemetry_queue_storage,
        &s_telemetry_queue_ctrl);
    configASSERT(s_telemetry_queue != NULL);

    /* 2. Initialize networking / demo uploader */
    ESP_ERROR_CHECK(firebase_uploader_init());

#if !CONFIG_TROLLEY_DEMO_SIM_MODE
    /* 3. Initialize shared I2C bus + MPU6050 + ADS1115 */
    ESP_ERROR_CHECK(i2c_bus_init());
    if (mpu6050_init() != ESP_OK) {
        ESP_LOGW(TAG, "MPU6050 offline at boot — continuing in degraded mode");
    }
    if (ads1115_init() != ESP_OK) {
        ESP_LOGW(TAG, "ADS1115 offline at boot — continuing in degraded mode");
    }
#endif

    /* 4. Create statically allocated dual-core FreeRTOS tasks */
    s_geom_task_handle = xTaskCreateStaticPinnedToCore(
        geometry_sample_task, "geom_500m", TASK_GEOM_STACK_WORDS, NULL,
        TASK_GEOM_PRIO, s_geom_stack, &s_geom_tcb, TASK_GEOM_CORE);

    s_imu_task_handle = xTaskCreateStaticPinnedToCore(
        imu_kalman_task, "imu_kalman", TASK_IMU_STACK_WORDS, NULL,
        TASK_IMU_PRIO, s_imu_stack, &s_imu_tcb, TASK_IMU_CORE);

    s_upload_task_handle = xTaskCreateStaticPinnedToCore(
        cloud_upload_task, "fb_upload", TASK_UPLOAD_STACK_WORDS, NULL,
        TASK_UPLOAD_PRIO, s_upload_stack, &s_upload_tcb, TASK_UPLOAD_CORE);

    s_health_task_handle = xTaskCreateStaticPinnedToCore(
        health_monitor_task, "rtos_health", TASK_HEALTH_STACK_WORDS, NULL,
        TASK_HEALTH_PRIO, s_health_stack, &s_health_tcb, TASK_HEALTH_CORE);

    configASSERT(s_geom_task_handle != NULL);
    configASSERT(s_imu_task_handle != NULL);
    configASSERT(s_upload_task_handle != NULL);
    configASSERT(s_health_task_handle != NULL);

#if !CONFIG_TROLLEY_DEMO_SIM_MODE
    /* 5. Attach hardware PCNT rotary encoder watchpoint -> GeometrySampleTask */
    ESP_ERROR_CHECK(encoder_distance_init(s_geom_task_handle, CONFIG_TROLLEY_CHECKPOINT_METERS));

    /* 6. Attach IRAM_ATTR GPIO interrupt on MPU6050 INT pin -> ImuTask */
    const gpio_config_t int_cfg = {
        .pin_bit_mask = (1ULL << PIN_MPU6050_INT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_POSEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&int_cfg));
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_MPU6050_INT, mpu_drdy_isr, NULL));
#endif

    ESP_LOGI(TAG, "All FreeRTOS tasks running (static allocation, TWDT armed).");
}

#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* ===================== Hardware Pin Map (ESP32) ===================== */
#define PIN_I2C_SDA              21
#define PIN_I2C_SCL              22
#define PIN_MPU6050_INT          23

#define PIN_ENC_CH_A             32   /* Quadrature rotary encoder Channel A */
#define PIN_ENC_CH_B             33   /* Quadrature rotary encoder Channel B */

/* ===================== I2C Bus Configuration ===================== */
#define I2C_BUS_FREQ_HZ          400000U
#define I2C_MUTEX_TIMEOUT_MS     50U
#define I2C_XFER_TIMEOUT_MS      20U
#define MPU6050_I2C_ADDR         0x68U
#define ADS1115_I2C_ADDR         0x48U

/* ===================== Rotary Encoder Calibration ===================== */
/* Standard encoder measuring wheel: ~63.66 mm diameter -> 200 mm circumference (5 rev/m)
 * With 600 PPR x 4x quadrature = 2400 counts/rev -> 12,000 counts/m (< 32,767 PCNT 16-bit max) */
#define WHEEL_DIAMETER_M         0.063662f
#define WHEEL_CIRCUMFERENCE_M    (3.14159265f * WHEEL_DIAMETER_M)
#define ENCODER_PPR              600U     /* Pulses per revolution */
#define ENCODER_QUAD_MULTIPLIER  4U       /* 4x quadrature decoding in PCNT */
#define ENCODER_COUNTS_PER_REV   (ENCODER_PPR * ENCODER_QUAD_MULTIPLIER)
#define ENCODER_GLITCH_NS        1000U    /* Hardware PCNT glitch filter (1 us) */

/* ===================== KTR Linear Sensor & Track Constants ===================== */
/* Indian Railways Broad Gauge: 1676.0 mm inner gauge, ~74.0 mm railhead width
 * -> ~1750.0 mm railhead center-to-center baseline used for cant (IRPWM).
 * Nominal 1676.0 mm sits at KTR mid-stroke (12.5 mm), giving 1663.5..1688.5 mm (+/-12.5 mm). */
#define TRACK_NOMINAL_GAUGE_MM   1676.0f
#define TRACK_RAILHEAD_WIDTH_MM  74.0f
#define TRACK_GAUGE_BASE_MM      1631.0f  /* 1676.0 - (32.5 ref offset + 12.5 mid-stroke) */

#define KTR_ADS_CHANNEL          0U       /* ADS1115 AIN0 (single-ended, ~15-bit usable positive span) */
#define KTR_NUM_SAMPLES          10U      /* Multi-sample average per checkpoint */
#define KTR_VOLTAGE_MIN_V        0.0f
#define KTR_VOLTAGE_MAX_V        4.0f
#define KTR_STROKE_MIN_MM        0.0f
#define KTR_STROKE_MAX_MM        25.0f
#define KTR_HEAD_LENGTH_MM       32.0f
#define KTR_MIN_PROTRUSION_MM    0.5f
#define KTR_REF_OFFSET_MM        (KTR_HEAD_LENGTH_MM + KTR_MIN_PROTRUSION_MM)

/* Broad Gauge maintenance alert thresholds (relative to 1676.0 mm nominal) */
#define GAUGE_TOLERANCE_POS_MM   10.0f
#define GAUGE_TOLERANCE_NEG_MM   (-6.0f)
#define CANT_MAX_LIMIT_MM        165.0f

/* ===================== FreeRTOS Task Architecture ===================== */
/* Core 1: Deterministic real-time sensing & estimation */
#define TASK_IMU_CORE            1
#define TASK_IMU_PRIO            6
#define TASK_IMU_STACK_WORDS     3072U
#define IMU_SAMPLE_PERIOD_MS     10U      /* 100 Hz Kalman update */

#define TASK_GEOM_CORE           1
#define TASK_GEOM_PRIO           5
#define TASK_GEOM_STACK_WORDS    3072U

/* Core 0: Wireless networking, offline buffering & health watchdog */
#define TASK_UPLOAD_CORE         0
#define TASK_UPLOAD_PRIO         3
#define TASK_UPLOAD_STACK_WORDS  4096U

#define TASK_HEALTH_CORE         0
#define TASK_HEALTH_PRIO         2
#define TASK_HEALTH_STACK_WORDS  2560U
#define HEALTH_REPORT_PERIOD_MS  5000U

/* Telemetry queue / offline buffer capacity (holds up to 32 checkpoints = 16 km at 500 m) */
#define TELEMETRY_QUEUE_LEN      32U

#endif /* APP_CONFIG_H */

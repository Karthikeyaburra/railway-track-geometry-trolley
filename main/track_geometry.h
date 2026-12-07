#ifndef TRACK_GEOMETRY_H
#define TRACK_GEOMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Bitmask status flags for each 500 m track geometry checkpoint */
#define TRACK_FLAG_NONE             0x00U
#define TRACK_FLAG_GAUGE_ALERT      0x01U  /* Gauge deviation outside tolerance */
#define TRACK_FLAG_CANT_ALERT       0x02U  /* Cant exceeds safety limit */
#define TRACK_FLAG_IMU_FAULT        0x04U  /* MPU6050 read error */
#define TRACK_FLAG_ADC_FAULT        0x08U  /* ADS1115 read error */
#define TRACK_FLAG_SIMULATED        0x80U  /* Generated in DEMO_SIM_MODE */

typedef struct {
    uint32_t seq_num;          /* Monotonic checkpoint sequence ID */
    uint32_t timestamp_ms;     /* Uptime timestamp (ms) */
    uint32_t chainage_m;       /* Cumulative track distance (m), e.g., 500, 1000, ... */
    float    ktr_voltage_v;    /* Averaged ADS1115 voltage (V) */
    float    ktr_distance_mm;  /* KTR sensor tip-to-rail distance (mm) */
    float    gauge_mm;         /* Calculated track gauge (mm, nominal 1676 mm BG) */
    float    roll_deg;         /* Kalman-filtered track roll angle (deg) */
    float    cant_mm;          /* Track cant / superelevation = gauge * sin(roll) (mm) */
    uint8_t  flags;            /* TRACK_FLAG_* bitmask */
    uint8_t  reserved;         /* Explicit zero padding for deterministic CRC */
    uint16_t crc16;            /* CRC16-CCITT over all preceding fields */
} track_sample_t;

/**
 * @brief Convert KTR linear displacement sensor voltage (V) to rod tip distance (mm).
 */
float track_ktr_voltage_to_distance_mm(float voltage_v);

/**
 * @brief Convert KTR sensor distance (mm) into full Broad Gauge width (mm).
 */
float track_compute_gauge_mm(float ktr_distance_mm);

/**
 * @brief Compute track cant (superelevation) in mm: cant = gauge_mm * sin(roll_rad).
 */
float track_compute_cant_mm(float gauge_mm, float roll_deg);

/**
 * @brief Evaluate maintenance tolerance flags for gauge and cant.
 */
uint8_t track_evaluate_alerts(float gauge_mm, float cant_mm);

/**
 * @brief Compute standard CRC16-CCITT (poly 0x1021, init 0xFFFF).
 */
uint16_t track_crc16_ccitt(const uint8_t *data, size_t len);

/**
 * @brief Populate and seal a track_sample_t record with CRC16.
 */
void track_sample_finalize(track_sample_t *sample);

/**
 * @brief Verify integrity of a sealed track_sample_t record.
 */
bool track_sample_verify(const track_sample_t *sample);

/**
 * @brief Format a single batched JSON payload for Firebase RTDB upload.
 *
 * @return Number of bytes written (excluding NUL), or -1 on buffer overflow.
 */
int track_sample_to_json(const track_sample_t *sample, char *out_buf, size_t out_len);

#endif /* TRACK_GEOMETRY_H */

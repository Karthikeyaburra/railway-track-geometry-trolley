#include "track_geometry.h"
#include "app_config.h"

#include <math.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

float track_ktr_voltage_to_distance_mm(float voltage_v)
{
    const float v_clamped = clamp_f(voltage_v, KTR_VOLTAGE_MIN_V, KTR_VOLTAGE_MAX_V);
    const float span_v    = KTR_VOLTAGE_MAX_V - KTR_VOLTAGE_MIN_V;
    const float span_mm   = KTR_STROKE_MAX_MM - KTR_STROKE_MIN_MM;

    float stroke_mm = KTR_STROKE_MIN_MM + ((v_clamped - KTR_VOLTAGE_MIN_V) * span_mm / span_v);
    stroke_mm = clamp_f(stroke_mm, KTR_STROKE_MIN_MM, KTR_STROKE_MAX_MM);

    return KTR_REF_OFFSET_MM + stroke_mm;
}

float track_compute_gauge_mm(float ktr_distance_mm)
{
    /* Total gauge = fixed trolley arm base + measured KTR displacement */
    return TRACK_GAUGE_BASE_MM + ktr_distance_mm;
}

float track_compute_cant_mm(float gauge_mm, float roll_deg)
{
    /* Indian Railways cant uses railhead center-to-center spacing (~1750 mm for BG) */
    const float center_to_center_mm = gauge_mm + TRACK_RAILHEAD_WIDTH_MM;
    const float roll_rad = roll_deg * (float)(M_PI / 180.0);
    return center_to_center_mm * sinf(roll_rad);
}

uint8_t track_evaluate_alerts(float gauge_mm, float cant_mm)
{
    uint8_t flags = TRACK_FLAG_NONE;
    const float gauge_dev = gauge_mm - TRACK_NOMINAL_GAUGE_MM;

    if ((gauge_dev > GAUGE_TOLERANCE_POS_MM) || (gauge_dev < GAUGE_TOLERANCE_NEG_MM)) {
        flags |= TRACK_FLAG_GAUGE_ALERT;
    }
    if (fabsf(cant_mm) > CANT_MAX_LIMIT_MM) {
        flags |= TRACK_FLAG_CANT_ALERT;
    }
    return flags;
}

uint16_t track_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    if (data == NULL) {
        return crc;
    }

    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (uint8_t bit = 0; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

void track_sample_finalize(track_sample_t *sample)
{
    if (sample == NULL) {
        return;
    }
    const size_t payload_len = offsetof(track_sample_t, crc16);
    sample->crc16 = track_crc16_ccitt((const uint8_t *)sample, payload_len);
}

bool track_sample_verify(const track_sample_t *sample)
{
    if (sample == NULL) {
        return false;
    }
    const size_t payload_len = offsetof(track_sample_t, crc16);
    const uint16_t expected  = track_crc16_ccitt((const uint8_t *)sample, payload_len);
    return (expected == sample->crc16);
}

int track_sample_to_json(const track_sample_t *sample, char *out_buf, size_t out_len)
{
    if ((sample == NULL) || (out_buf == NULL) || (out_len == 0U)) {
        return -1;
    }

    int written = snprintf(
        out_buf,
        out_len,
        "{\"seq\":%lu,\"ts_ms\":%lu,\"chainage_m\":%lu,"
        "\"ktr_v\":%.3f,\"ktr_mm\":%.3f,\"gauge_mm\":%.2f,"
        "\"roll_deg\":%.3f,\"cant_mm\":%.2f,\"flags\":%u,\"crc16\":\"0x%04X\"}",
        (unsigned long)sample->seq_num,
        (unsigned long)sample->timestamp_ms,
        (unsigned long)sample->chainage_m,
        (double)sample->ktr_voltage_v,
        (double)sample->ktr_distance_mm,
        (double)sample->gauge_mm,
        (double)sample->roll_deg,
        (double)sample->cant_mm,
        (unsigned int)sample->flags,
        (unsigned int)sample->crc16
    );

    if ((written < 0) || ((size_t)written >= out_len)) {
        return -1;
    }
    return written;
}

#include "app_config.h"
#include "kalman_1d.h"
#include "track_geometry.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_tests_run    = 0;
static int s_tests_failed = 0;

#define ASSERT_TRUE(expr)                                                           \
    do {                                                                            \
        s_tests_run++;                                                              \
        if (!(expr)) {                                                              \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #expr);       \
            s_tests_failed++;                                                       \
        }                                                                           \
    } while (0)

#define ASSERT_NEAR(actual, expected, tol)                                          \
    do {                                                                            \
        s_tests_run++;                                                              \
        float _a = (actual);                                                        \
        float _e = (expected);                                                      \
        if (fabsf(_a - _e) > (tol)) {                                               \
            fprintf(stderr, "FAIL [%s:%d]: got %.4f, expected %.4f (tol %.4f)\n",   \
                    __FILE__, __LINE__, (double)_a, (double)_e, (double)(tol));     \
            s_tests_failed++;                                                       \
        }                                                                           \
    } while (0)

static void test_ktr_linear_mapping_and_clamping(void)
{
    /* 0.0 V -> 32.5 mm ref offset -> 1663.5 mm (-12.5 mm tight gauge) */
    const float d_min = track_ktr_voltage_to_distance_mm(0.0f);
    ASSERT_NEAR(d_min, 32.5f, 0.001f);
    ASSERT_NEAR(track_compute_gauge_mm(d_min), 1663.5f, 0.01f);

    /* 2.0 V (mid-stroke = 12.5 mm) -> 45.0 mm -> 1676.0 mm nominal Broad Gauge */
    const float d_mid = track_ktr_voltage_to_distance_mm(2.0f);
    ASSERT_NEAR(d_mid, 45.0f, 0.001f);
    ASSERT_NEAR(track_compute_gauge_mm(d_mid), 1676.0f, 0.01f);

    /* 4.0 V (full stroke = 25.0 mm) -> 57.5 mm -> 1688.5 mm (+12.5 mm wide gauge) */
    const float d_max = track_ktr_voltage_to_distance_mm(4.0f);
    ASSERT_NEAR(d_max, 57.5f, 0.001f);
    ASSERT_NEAR(track_compute_gauge_mm(d_max), 1688.5f, 0.01f);

    /* Out-of-range voltages must clamp cleanly to [0, 25] mm stroke */
    ASSERT_NEAR(track_ktr_voltage_to_distance_mm(-0.5f), 32.5f, 0.001f);
    ASSERT_NEAR(track_ktr_voltage_to_distance_mm(4.5f), 57.5f, 0.001f);
}

static void test_cant_calculation_and_alerts(void)
{
    /* (1676 + 74) mm center-to-center * sin(4.5 deg) = 137.30 mm (within 165 mm limit) */
    const float cant_curve = track_compute_cant_mm(1676.0f, 4.5f);
    ASSERT_NEAR(cant_curve, 137.30f, 0.2f);
    ASSERT_TRUE(track_evaluate_alerts(1676.0f, cant_curve) == TRACK_FLAG_NONE);

    /* Tight gauge (-8 mm) and wide gauge (+12 mm) both trigger TRACK_FLAG_GAUGE_ALERT */
    ASSERT_TRUE((track_evaluate_alerts(1668.0f, 40.0f) & TRACK_FLAG_GAUGE_ALERT) != 0U);
    ASSERT_TRUE((track_evaluate_alerts(1688.0f, 40.0f) & TRACK_FLAG_GAUGE_ALERT) != 0U);

    /* Excessive cant (> 165 mm) -> triggers TRACK_FLAG_CANT_ALERT */
    const float cant_high = track_compute_cant_mm(1676.0f, 6.0f); /* ~182.93 mm */
    ASSERT_TRUE((track_evaluate_alerts(1676.0f, cant_high) & TRACK_FLAG_CANT_ALERT) != 0U);
}

static void test_kalman_rejects_rail_joint_vibration_and_gyro_bias(void)
{
    kalman_1d_t kf;
    kalman_1d_init(&kf, 0.0f);

    const float dt = 0.01f; /* 100 Hz */
    float est = 0.0f;

    /* Run 10 seconds at true roll = 4.0 deg with +0.5 dps gyro bias and +3.0 deg shock spikes */
    for (int step = 0; step < 1000; step++) {
        const float shock = ((step % 25) == 0) ? 3.0f : 0.0f;
        est = kalman_1d_update(&kf, 4.0f + shock, 0.5f, dt);
    }

    /* Filter must track 4.0 deg closely and reject the 3.0 deg rail-joint spikes */
    ASSERT_NEAR(est, 4.0f, 0.35f);
    ASSERT_NEAR(kf.bias_dps, 0.5f, 0.25f);
}

static void test_crc_and_batched_json_payload(void)
{
    track_sample_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.seq_num         = 3U;
    rec.timestamp_ms    = 15000U;
    rec.chainage_m      = 1500U;
    rec.ktr_voltage_v   = 0.48f;
    rec.ktr_distance_mm = track_ktr_voltage_to_distance_mm(rec.ktr_voltage_v);
    rec.gauge_mm        = track_compute_gauge_mm(rec.ktr_distance_mm);
    rec.roll_deg        = 3.25f;
    rec.cant_mm         = track_compute_cant_mm(rec.gauge_mm, rec.roll_deg);
    rec.flags           = track_evaluate_alerts(rec.gauge_mm, rec.cant_mm);

    track_sample_finalize(&rec);
    ASSERT_TRUE(track_sample_verify(&rec));

    char json[256];
    const int n = track_sample_to_json(&rec, json, sizeof(json));
    ASSERT_TRUE(n > 0);
    ASSERT_TRUE(strstr(json, "\"chainage_m\":1500") != NULL);
    ASSERT_TRUE(strstr(json, "\"cant_mm\":") != NULL);
    printf("Sample JSON: %s\n", json);

    /* Bit flip must fail CRC16 check */
    rec.chainage_m ^= 0x01U;
    ASSERT_TRUE(!track_sample_verify(&rec));
}

int main(void)
{
    test_ktr_linear_mapping_and_clamping();
    test_cant_calculation_and_alerts();
    test_kalman_rejects_rail_joint_vibration_and_gyro_bias();
    test_crc_and_batched_json_payload();

    printf("Host C tests complete: %d assertions, %d failed\n", s_tests_run, s_tests_failed);
    return (s_tests_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}

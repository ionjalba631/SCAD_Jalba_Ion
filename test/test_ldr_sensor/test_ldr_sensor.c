/**
 * @file    test_ldr_sensor.c
 * @brief   Platform-independent unit tests for LdrSensor DMA filtering & formulas.
 */

#include "ldr_sensor.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static int g_run = 0;
static int g_fail = 0;

static bool approx_eq(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

#define ASSERT_TRUE(cond)                                                     \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
            return false;                                                     \
        }                                                                     \
    } while (0)

#define RUN_TEST(fn)                                                          \
    do {                                                                      \
        g_run++;                                                              \
        if (fn()) { printf("[PASS] %s\n", #fn); }                             \
        else      { g_fail++; printf("[FAIL] %s\n", #fn); }                   \
    } while (0)

static bool test_midscale_equals_r5(void)
{
    /* Half-scale voltage (1.65 V) => R_LDR must equal R5 = 1000 Ohm and brightness = 50% */
    Ldr_Config_t cfg;
    Ldr_ConfigDefault(&cfg);

    uint16_t buf[4] = { 2047U, 2048U, 2047U, 2048U }; /* avg = 2047.5 = 4095 / 2 */
    Ldr_Measurement_t m;

    ASSERT_TRUE(Ldr_ProcessBuffer(&cfg, buf, 4U, &m));
    ASSERT_TRUE(approx_eq(m.adc_avg, 2047.5f, 0.01f));
    ASSERT_TRUE(approx_eq(m.voltage_v, 1.65f, 0.005f));
    ASSERT_TRUE(approx_eq(m.resistance_ohm, 1000.0f, 5.0f));
    ASSERT_TRUE(approx_eq(m.brightness_pct, 50.0f, 0.1f));
    ASSERT_TRUE(m.saturated_dark == false);
    return true;
}

static bool test_bright_and_dark_extremes(void)
{
    Ldr_Config_t cfg;
    Ldr_ConfigDefault(&cfg);

    /* Very bright: ADC = 0 -> V = 0 V, R = 0 Ohm, Brightness = 100% */
    uint16_t bright_buf[4] = { 0U, 0U, 0U, 0U };
    Ldr_Measurement_t m_bright;
    ASSERT_TRUE(Ldr_ProcessBuffer(&cfg, bright_buf, 4U, &m_bright));
    ASSERT_TRUE(approx_eq(m_bright.voltage_v, 0.0f, 0.001f));
    ASSERT_TRUE(approx_eq(m_bright.resistance_ohm, 0.0f, 0.001f));
    ASSERT_TRUE(approx_eq(m_bright.brightness_pct, 100.0f, 0.01f));

    /* Complete darkness: ADC = 4095 -> V = 3.3 V, clamped R, Brightness = 0% */
    uint16_t dark_buf[4] = { 4095U, 4095U, 4095U, 4095U };
    Ldr_Measurement_t m_dark;
    ASSERT_TRUE(Ldr_ProcessBuffer(&cfg, dark_buf, 4U, &m_dark));
    ASSERT_TRUE(approx_eq(m_dark.voltage_v, 3.3f, 0.001f));
    ASSERT_TRUE(m_dark.saturated_dark == true);
    ASSERT_TRUE(approx_eq(m_dark.resistance_ohm, LDR_MAX_RESISTANCE_OHM, 1.0f));
    ASSERT_TRUE(approx_eq(m_dark.brightness_pct, 0.0f, 0.01f));
    return true;
}

static bool test_custom_reference_calibration(void)
{
    Ldr_Config_t cfg;
    Ldr_ConfigDefault(&cfg);
    cfg.adc_ref = 3000.0f;

    uint16_t buf[4] = { 1500U, 1500U, 1500U, 1500U };
    Ldr_Measurement_t m;
    ASSERT_TRUE(Ldr_ProcessBuffer(&cfg, buf, 4U, &m));
    ASSERT_TRUE(approx_eq(m.brightness_pct, 50.0f, 0.01f));
    return true;
}

int main(void)
{
    RUN_TEST(test_midscale_equals_r5);
    RUN_TEST(test_bright_and_dark_extremes);
    RUN_TEST(test_custom_reference_calibration);
    printf("Summary: %d/%d passed.\n", g_run - g_fail, g_run);
    return (g_fail == 0) ? 0 : 1;
}

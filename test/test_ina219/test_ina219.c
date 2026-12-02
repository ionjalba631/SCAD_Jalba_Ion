/**
 * @file    test_ina219.c
 * @brief   Unit tests for INA219 calibration, register decoding, and PWM power math.
 */

#include "ina219.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

static int g_run = 0;
static int g_fail = 0;

static bool approx(float a, float b, float tol) { return fabsf(a - b) <= tol; }
#define ASSERT_TRUE(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); return false; } } while (0)
#define RUN_TEST(fn)   do { g_run++; if (fn()) printf("[PASS] %s\n", #fn); else { g_fail++; printf("[FAIL] %s\n", #fn); } } while (0)

static bool test_calibration_and_pwm_power(void)
{
    /* R1 = R010 = 0.010 Ohm, I_LSB = 0.0001 A => Cal = 40960 */
    uint16_t cal = INA219_ComputeCalibration(0.0001f, 0.010f);
    ASSERT_TRUE(cal == 40960U);

    /* At D = 0.5 (GS = 2048), I0 = 19.5 mA, I_med = 9.75 mA, R_L = 100 Ohm:
     *   P_teor = 0.5 * (0.0195)^2 * 100 = 19.0125 mW
     *   P_RL   = 0.00975 * 0.0195 * 100 = 19.0125 mW
     *   P_naiv = (0.00975)^2 * 100      =  9.50625 mW (underestimates by 1/D = 2x!) */
    Ina219_PwmPower_t p;
    INA219_ComputePwmPower(2048U, 9.75f, 19.5f, 100.0f, &p);

    ASSERT_TRUE(approx(p.duty_cycle, 0.5f, 0.001f));
    ASSERT_TRUE(approx(p.p_teor_mw, 19.0125f, 0.05f));
    ASSERT_TRUE(approx(p.p_rl_mw,   19.0125f, 0.05f));
    ASSERT_TRUE(approx(p.p_naiv_mw,  9.50625f, 0.05f));
    ASSERT_TRUE(approx(p.p_rl_mw / p.p_naiv_mw, 2.0f, 0.01f));
    return true;
}

int main(void)
{
    RUN_TEST(test_calibration_and_pwm_power);
    printf("Summary: %d/%d passed.\n", g_run - g_fail, g_run);
    return (g_fail == 0) ? 0 : 1;
}

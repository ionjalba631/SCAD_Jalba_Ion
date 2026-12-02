/**
 * @file    test_pid.c
 * @brief   Unit tests for discrete PID controller (anti-windup, derivative on
 *          measurement, bumpless transfer, and IAE calculation).
 */

#include "pid_controller.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

static int g_run = 0;
static int g_fail = 0;
static bool approx(float a, float b, float tol) { return fabsf(a - b) <= tol; }
#define ASSERT_TRUE(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); return false; } } while (0)
#define RUN_TEST(fn)   do { g_run++; if (fn()) printf("[PASS] %s\n", #fn); else { g_fail++; printf("[FAIL] %s\n", #fn); } } while (0)

static bool test_no_setpoint_derivative_kick(void)
{
    Pid_Controller_t pid;
    PID_Init(&pid, 40.0f, 0.0f, 10.0f, 0.01f, 0.05f, 0.0f, 4095.0f);

    (void)PID_Update(&pid, 40.0f, 40.0f);
    /* Sudden step in setpoint 40 -> 60 with constant y = 40: D must remain 0 */
    float u = PID_Update(&pid, 60.0f, 40.0f);
    ASSERT_TRUE(approx(pid.d_term, 0.0f, 0.001f));
    ASSERT_TRUE(approx(u, 800.0f, 0.5f));
    return true;
}

static bool test_anti_windup_clamping(void)
{
    Pid_Controller_t pid_aw, pid_noaw;
    PID_Init(&pid_aw,   50.0f, 200.0f, 0.0f, 0.01f, 0.05f, 0.0f, 4095.0f);
    PID_Init(&pid_noaw, 50.0f, 200.0f, 0.0f, 0.01f, 0.05f, 0.0f, 4095.0f);
    PID_SetAntiWindup(&pid_aw, true);
    PID_SetAntiWindup(&pid_noaw, false);

    /* Bright disturbance: y = 80% > r = 40% (e = -40%) saturates u at 0 for 2 s */
    for (int k = 0; k < 200; k++) {
        (void)PID_Update(&pid_aw,   40.0f, 80.0f);
        (void)PID_Update(&pid_noaw, 40.0f, 80.0f);
    }

    /* With AW1, integrator stayed near 0; with AW0, integrator wound deep negative */
    ASSERT_TRUE(pid_aw.i_term >= -1.0f);
    ASSERT_TRUE(pid_noaw.i_term < -10000.0f);

    /* Disturbance removed (y drops to 30%, e = +10%): AW1 recovers immediately, AW0 stays stuck at 0 */
    float u_aw   = PID_Update(&pid_aw,   40.0f, 30.0f);
    float u_noaw = PID_Update(&pid_noaw, 40.0f, 30.0f);
    ASSERT_TRUE(u_aw > 400.0f);
    ASSERT_TRUE(approx(u_noaw, 0.0f, 0.1f));
    return true;
}

static bool test_bumpless_transfer_and_iae(void)
{
    Pid_Controller_t pid;
    PID_Init(&pid, 30.0f, 100.0f, 1.0f, 0.01f, 0.05f, 0.0f, 4095.0f);

    PID_BumplessInit(&pid, 1500.0f, 50.0f);
    /* At r == y == 50%, output must stay right at 1500 without bump */
    float u = PID_Update(&pid, 50.0f, 50.0f);
    ASSERT_TRUE(approx(u, 1500.0f, 0.5f));

    /* IAE for e = 10% over 10 steps of Ts = 0.01s => 10 * 10 * 0.01 = 1.0 %*s */
    PID_Reset(&pid);
    for (int k = 0; k < 10; k++) (void)PID_Update(&pid, 60.0f, 50.0f);
    ASSERT_TRUE(approx(pid.iae, 1.0f, 0.01f));
    return true;
}

int main(void)
{
    RUN_TEST(test_no_setpoint_derivative_kick);
    RUN_TEST(test_anti_windup_clamping);
    RUN_TEST(test_bumpless_transfer_and_iae);
    printf("Summary: %d/%d passed.\n", g_run - g_fail, g_run);
    return (g_fail == 0) ? 0 : 1;
}

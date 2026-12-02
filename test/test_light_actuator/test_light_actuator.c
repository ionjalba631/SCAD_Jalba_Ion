/**
 * @file    test_light_actuator.c
 * @brief   Platform-independent unit tests for the LightActuator library
 *          using mock GPIO and mock millisecond tick callbacks (no STM32 HAL needed).
 */

#include "light_actuator.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* -------------------------------------------------------------------------- */
/* Mock hardware context & callbacks                                          */
/* -------------------------------------------------------------------------- */

typedef struct {
    bool     pin_level;
    uint32_t write_calls;
    uint32_t tick_ms;
} MockHw_t;

static void Mock_WritePin(void *ctx, bool level)
{
    MockHw_t *hw = (MockHw_t *)ctx;
    hw->pin_level = level;
    hw->write_calls++;
}

static bool Mock_ReadPin(void *ctx)
{
    const MockHw_t *hw = (const MockHw_t *)ctx;
    return hw->pin_level;
}

static uint32_t Mock_GetTickMs(void *ctx)
{
    const MockHw_t *hw = (const MockHw_t *)ctx;
    return hw->tick_ms;
}

static Light_HwInterface_t Make_MockInterface(MockHw_t *hw)
{
    Light_HwInterface_t iface = {
        .write_pin   = Mock_WritePin,
        .read_pin    = Mock_ReadPin,
        .get_tick_ms = Mock_GetTickMs,
        .ctx         = hw
    };
    return iface;
}

/* -------------------------------------------------------------------------- */
/* Minimal zero-dependency test assertions                                    */
/* -------------------------------------------------------------------------- */

static int g_tests_run    = 0;
static int g_tests_failed = 0;

#define TEST_ASSERT(cond)                                                     \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("  [FAIL] %s:%d: assertion failed: %s\n",                  \
                   __FILE__, __LINE__, #cond);                                \
            return false;                                                     \
        }                                                                     \
    } while (0)

#define RUN_TEST(fn)                                                          \
    do {                                                                      \
        g_tests_run++;                                                        \
        if (fn()) {                                                           \
            printf("[PASS] %s\n", #fn);                                       \
        } else {                                                              \
            g_tests_failed++;                                                 \
            printf("[FAIL] %s\n", #fn);                                       \
        }                                                                     \
    } while (0)

/* -------------------------------------------------------------------------- */
/* Unit tests                                                                 */
/* -------------------------------------------------------------------------- */

static bool test_null_and_uninitialized_guards(void)
{
    Light_Handle_t handle = {0};
    MockHw_t mock = {0};
    Light_HwInterface_t hw = Make_MockInterface(&mock);

    TEST_ASSERT(Light_Init(NULL, &hw, LIGHT_POLARITY_ACTIVE_HIGH, LIGHT_STATE_OFF) == LIGHT_ERR_NULL_PTR);
    TEST_ASSERT(Light_Init(&handle, NULL, LIGHT_POLARITY_ACTIVE_HIGH, LIGHT_STATE_OFF) == LIGHT_ERR_NULL_PTR);

    Light_HwInterface_t bad_hw = hw;
    bad_hw.write_pin = NULL;
    TEST_ASSERT(Light_Init(&handle, &bad_hw, LIGHT_POLARITY_ACTIVE_HIGH, LIGHT_STATE_OFF) == LIGHT_ERR_NULL_PTR);

    /* Uninitialized handle must reject commands */
    TEST_ASSERT(Light_TurnOn(&handle) == LIGHT_ERR_NOT_INIT);
    TEST_ASSERT(Light_TurnOff(&handle) == LIGHT_ERR_NOT_INIT);
    TEST_ASSERT(Light_Toggle(&handle) == LIGHT_ERR_NOT_INIT);
    TEST_ASSERT(Light_IsOn(&handle) == false);

    return true;
}

static bool test_active_high_on_off_and_toggle(void)
{
    Light_Handle_t handle;
    MockHw_t mock = { .pin_level = true, .write_calls = 0U, .tick_ms = 0U };
    Light_HwInterface_t hw = Make_MockInterface(&mock);

    TEST_ASSERT(Light_Init(&handle, &hw, LIGHT_POLARITY_ACTIVE_HIGH, LIGHT_STATE_OFF) == LIGHT_OK);
    TEST_ASSERT(mock.pin_level == false);
    TEST_ASSERT(Light_GetState(&handle) == LIGHT_STATE_OFF);
    TEST_ASSERT(Light_GetToggleCount(&handle) == 0U);

    /* Turn ON */
    TEST_ASSERT(Light_TurnOn(&handle) == LIGHT_OK);
    TEST_ASSERT(mock.pin_level == true);
    TEST_ASSERT(Light_IsOn(&handle) == true);
    TEST_ASSERT(Light_GetToggleCount(&handle) == 1U);

    /* Idempotent TurnOn should not increment toggle count */
    TEST_ASSERT(Light_TurnOn(&handle) == LIGHT_OK);
    TEST_ASSERT(Light_GetToggleCount(&handle) == 1U);

    /* Toggle -> OFF */
    TEST_ASSERT(Light_Toggle(&handle) == LIGHT_OK);
    TEST_ASSERT(mock.pin_level == false);
    TEST_ASSERT(Light_IsOn(&handle) == false);
    TEST_ASSERT(Light_GetToggleCount(&handle) == 2U);

    /* Toggle -> ON */
    TEST_ASSERT(Light_Toggle(&handle) == LIGHT_OK);
    TEST_ASSERT(mock.pin_level == true);
    TEST_ASSERT(Light_IsOn(&handle) == true);
    TEST_ASSERT(Light_GetToggleCount(&handle) == 3U);

    /* Turn OFF */
    TEST_ASSERT(Light_TurnOff(&handle) == LIGHT_OK);
    TEST_ASSERT(mock.pin_level == false);
    TEST_ASSERT(Light_GetToggleCount(&handle) == 4U);

    return true;
}

static bool test_active_low_polarity(void)
{
    Light_Handle_t handle;
    MockHw_t mock = { .pin_level = false, .write_calls = 0U, .tick_ms = 0U };
    Light_HwInterface_t hw = Make_MockInterface(&mock);

    TEST_ASSERT(Light_Init(&handle, &hw, LIGHT_POLARITY_ACTIVE_LOW, LIGHT_STATE_OFF) == LIGHT_OK);
    /* Active-low OFF -> physical pin HIGH */
    TEST_ASSERT(mock.pin_level == true);
    TEST_ASSERT(Light_IsOn(&handle) == false);

    /* Active-low ON -> physical pin LOW */
    TEST_ASSERT(Light_TurnOn(&handle) == LIGHT_OK);
    TEST_ASSERT(mock.pin_level == false);
    TEST_ASSERT(Light_IsOn(&handle) == true);

    TEST_ASSERT(Light_TurnOff(&handle) == LIGHT_OK);
    TEST_ASSERT(mock.pin_level == true);
    TEST_ASSERT(Light_IsOn(&handle) == false);

    return true;
}

static bool test_open_loop_pulse_and_tick_wraparound(void)
{
    Light_Handle_t handle;
    /* Start near uint32_t overflow boundary to verify wrap-around safety */
    MockHw_t mock = { .pin_level = false, .write_calls = 0U, .tick_ms = 0xFFFFFFF0U };
    Light_HwInterface_t hw = Make_MockInterface(&mock);

    TEST_ASSERT(Light_Init(&handle, &hw, LIGHT_POLARITY_ACTIVE_HIGH, LIGHT_STATE_OFF) == LIGHT_OK);
    TEST_ASSERT(Light_PulseOn(&handle, 0U) == LIGHT_ERR_INVALID);
    TEST_ASSERT(Light_PulseOn(&handle, 50U) == LIGHT_OK);
    TEST_ASSERT(Light_IsOn(&handle) == true);
    TEST_ASSERT(mock.pin_level == true);

    /* After 49 ms (wrapped around 0): still ON */
    mock.tick_ms += 49U;
    TEST_ASSERT(Light_Update(&handle) == LIGHT_OK);
    TEST_ASSERT(Light_IsOn(&handle) == true);

    /* After 50 ms total: automatically turns OFF */
    mock.tick_ms += 1U;
    TEST_ASSERT(Light_Update(&handle) == LIGHT_OK);
    TEST_ASSERT(Light_IsOn(&handle) == false);
    TEST_ASSERT(mock.pin_level == false);

    return true;
}

static bool test_open_loop_auto_cycle(void)
{
    Light_Handle_t handle;
    MockHw_t mock = { .pin_level = false, .write_calls = 0U, .tick_ms = 100U };
    Light_HwInterface_t hw = Make_MockInterface(&mock);

    TEST_ASSERT(Light_Init(&handle, &hw, LIGHT_POLARITY_ACTIVE_HIGH, LIGHT_STATE_OFF) == LIGHT_OK);
    TEST_ASSERT(Light_StartAutoCycle(&handle, 1000U, 500U) == LIGHT_OK);
    TEST_ASSERT(Light_IsAutoCycleActive(&handle) == true);
    TEST_ASSERT(Light_IsOn(&handle) == true);

    /* 999 ms elapsed -> still ON */
    mock.tick_ms += 999U;
    TEST_ASSERT(Light_Update(&handle) == LIGHT_OK);
    TEST_ASSERT(Light_IsOn(&handle) == true);

    /* 1000 ms elapsed -> switches OFF */
    mock.tick_ms += 1U;
    TEST_ASSERT(Light_Update(&handle) == LIGHT_OK);
    TEST_ASSERT(Light_IsOn(&handle) == false);

    /* 499 ms elapsed in OFF -> still OFF */
    mock.tick_ms += 499U;
    TEST_ASSERT(Light_Update(&handle) == LIGHT_OK);
    TEST_ASSERT(Light_IsOn(&handle) == false);

    /* 500 ms elapsed in OFF -> switches ON */
    mock.tick_ms += 1U;
    TEST_ASSERT(Light_Update(&handle) == LIGHT_OK);
    TEST_ASSERT(Light_IsOn(&handle) == true);

    /* Stop cycle -> OFF and inactive */
    TEST_ASSERT(Light_StopAutoCycle(&handle) == LIGHT_OK);
    TEST_ASSERT(Light_IsAutoCycleActive(&handle) == false);
    TEST_ASSERT(Light_IsOn(&handle) == false);

    return true;
}

int main(void)
{
    printf("=== LightActuator Unit Tests (Platform-Independent) ===\n");
    RUN_TEST(test_null_and_uninitialized_guards);
    RUN_TEST(test_active_high_on_off_and_toggle);
    RUN_TEST(test_active_low_polarity);
    RUN_TEST(test_open_loop_pulse_and_tick_wraparound);
    RUN_TEST(test_open_loop_auto_cycle);

    printf("Summary: %d/%d tests passed.\n", g_tests_run - g_tests_failed, g_tests_run);
    return (g_tests_failed == 0) ? 0 : 1;
}

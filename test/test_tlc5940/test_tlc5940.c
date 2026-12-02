/**
 * @file    test_tlc5940.c
 * @brief   Platform-independent unit tests for TLC5940 192-bit frame packing & API.
 */

#include "tlc5940.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint8_t  last_frame[TLC5940_FRAME_BYTES];
    uint32_t tx_count;
    uint32_t latch_count;
    bool     xerr_fault;
} MockTlcHw_t;

static bool Mock_SpiTx(void *ctx, const uint8_t *data, size_t len)
{
    MockTlcHw_t *m = (MockTlcHw_t *)ctx;
    if (len != TLC5940_FRAME_BYTES) return false;
    memcpy(m->last_frame, data, len);
    m->tx_count++;
    return true;
}

static void Mock_Latch(void *ctx)
{
    MockTlcHw_t *m = (MockTlcHw_t *)ctx;
    m->latch_count++;
}

static bool Mock_ReadXerr(void *ctx)
{
    const MockTlcHw_t *m = (const MockTlcHw_t *)ctx;
    return m->xerr_fault;
}

static int g_run = 0;
static int g_fail = 0;

#define ASSERT_TRUE(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); return false; } } while (0)
#define RUN_TEST(fn)   do { g_run++; if (fn()) printf("[PASS] %s\n", #fn); else { g_fail++; printf("[FAIL] %s\n", #fn); } } while (0)

static bool test_pack_out15_to_out0(void)
{
    uint16_t gs[TLC5940_NUM_CHANNELS] = {0};
    uint8_t frame[TLC5940_FRAME_BYTES] = {0};

    gs[15] = 0xABC; /* bytes 0..1 high nibble */
    gs[3]  = 0xFFF; /* White LED1: pair 6 hi -> byte 18 = 0xFF, byte 19 hi = 0xF */
    gs[2]  = 0x123; /* Red   D1  : pair 6 lo -> byte 19 lo = 0x1, byte 20 = 0x23 */
    gs[1]  = 0x456; /* Green D1  : pair 7 hi -> byte 21 = 0x45, byte 22 hi = 0x6 */
    gs[0]  = 0x789; /* Blue  D1  : pair 7 lo -> byte 22 lo = 0x7, byte 23 = 0x89 */

    Tlc5940_PackFrame(gs, frame);

    ASSERT_TRUE(frame[0]  == 0xAB);
    ASSERT_TRUE(frame[1]  == 0xC0);
    ASSERT_TRUE(frame[18] == 0xFF);
    ASSERT_TRUE(frame[19] == 0xF1);
    ASSERT_TRUE(frame[20] == 0x23);
    ASSERT_TRUE(frame[21] == 0x45);
    ASSERT_TRUE(frame[22] == 0x67);
    ASSERT_TRUE(frame[23] == 0x89);
    return true;
}

static bool test_set_rgb_white_and_current(void)
{
    MockTlcHw_t mock = {0};
    Tlc5940_Hw_t hw = {
        .spi_transmit    = Mock_SpiTx,
        .request_latch   = Mock_Latch,
        .read_xerr_fault = Mock_ReadXerr,
        .ctx             = &mock
    };
    Tlc5940_Handle_t tlc;

    ASSERT_TRUE(Tlc5940_Init(&tlc, &hw));
    ASSERT_TRUE(mock.tx_count == 1U && mock.latch_count == 1U);

    ASSERT_TRUE(Tlc5940_SetRGB(&tlc, 4095U, 2048U, 5000U)); /* 5000 clamps to 4095 */
    ASSERT_TRUE(Tlc5940_GetChannel(&tlc, TLC5940_CH_RED)   == 4095U);
    ASSERT_TRUE(Tlc5940_GetChannel(&tlc, TLC5940_CH_GREEN) == 2048U);
    ASSERT_TRUE(Tlc5940_GetChannel(&tlc, TLC5940_CH_BLUE)  == 4095U);

    ASSERT_TRUE(Tlc5940_SetWhite(&tlc, 1024U));
    ASSERT_TRUE(Tlc5940_GetChannel(&tlc, TLC5940_CH_WHITE) == 1024U);

    /* R10 = 2 kOhm => I_MAX ~= 39.1 / 2.0 = 19.55 mA */
    ASSERT_TRUE(fabsf(Tlc5940_ComputeMaxCurrentMa(2.0f) - 19.55f) < 0.01f);

    mock.xerr_fault = true;
    ASSERT_TRUE(Tlc5940_HasError(&tlc) == true);
    return true;
}

int main(void)
{
    RUN_TEST(test_pack_out15_to_out0);
    RUN_TEST(test_set_rgb_white_and_current);
    printf("Summary: %d/%d passed.\n", g_run - g_fail, g_run);
    return (g_fail == 0) ? 0 : 1;
}

/**
 * @file    tlc5940.c
 * @brief   Implementation of platform-independent TLC5940 16-channel 12-bit PWM driver.
 */

#include "tlc5940.h"
#include <string.h>

static uint16_t Tlc_Clamp12(uint16_t val)
{
    return (val > TLC5940_MAX_GS) ? TLC5940_MAX_GS : val;
}

void Tlc5940_PackFrame(const uint16_t gs[TLC5940_NUM_CHANNELS],
                       uint8_t frame[TLC5940_FRAME_BYTES])
{
    if ((gs == NULL) || (frame == NULL))
    {
        return;
    }

    /* Pack 8 channel pairs (OUT15..OUT14 down to OUT1..OUT0) into 24 bytes (192 bits) */
    for (uint8_t pair = 0U; pair < 8U; pair++)
    {
        uint16_t hi = Tlc_Clamp12(gs[15U - (2U * pair)]);
        uint16_t lo = Tlc_Clamp12(gs[14U - (2U * pair)]);

        frame[(3U * pair) + 0U] = (uint8_t)((hi >> 4U) & 0xFFU);
        frame[(3U * pair) + 1U] = (uint8_t)(((hi & 0x0FU) << 4U) | ((lo >> 8U) & 0x0FU));
        frame[(3U * pair) + 2U] = (uint8_t)(lo & 0xFFU);
    }
}

bool Tlc5940_Init(Tlc5940_Handle_t *handle, const Tlc5940_Hw_t *hw)
{
    if ((handle == NULL) || (hw == NULL) || (hw->spi_transmit == NULL) || (hw->request_latch == NULL))
    {
        return false;
    }

    handle->hw = *hw;
    memset(handle->gs, 0, sizeof(handle->gs));
    memset(handle->frame, 0, sizeof(handle->frame));
    handle->initialized = true;

    return Tlc5940_Update(handle);
}

bool Tlc5940_SetChannel(Tlc5940_Handle_t *handle, uint8_t channel, uint16_t value)
{
    if ((handle == NULL) || (!handle->initialized) || (channel >= TLC5940_NUM_CHANNELS))
    {
        return false;
    }

    handle->gs[channel] = Tlc_Clamp12(value);
    return true;
}

bool Tlc5940_Update(Tlc5940_Handle_t *handle)
{
    if ((handle == NULL) || (!handle->initialized))
    {
        return false;
    }

    Tlc5940_PackFrame(handle->gs, handle->frame);

    if (!handle->hw.spi_transmit(handle->hw.ctx, handle->frame, TLC5940_FRAME_BYTES))
    {
        return false;
    }

    handle->hw.request_latch(handle->hw.ctx);
    return true;
}

bool Tlc5940_SetRGB(Tlc5940_Handle_t *handle, uint16_t r, uint16_t g, uint16_t b)
{
    if ((handle == NULL) || (!handle->initialized))
    {
        return false;
    }

    handle->gs[TLC5940_CH_RED]   = Tlc_Clamp12(r);
    handle->gs[TLC5940_CH_GREEN] = Tlc_Clamp12(g);
    handle->gs[TLC5940_CH_BLUE]  = Tlc_Clamp12(b);

    return Tlc5940_Update(handle);
}

bool Tlc5940_SetWhite(Tlc5940_Handle_t *handle, uint16_t level)
{
    if ((handle == NULL) || (!handle->initialized))
    {
        return false;
    }

    handle->gs[TLC5940_CH_WHITE] = Tlc_Clamp12(level);
    return Tlc5940_Update(handle);
}

bool Tlc5940_SetExtLed(Tlc5940_Handle_t *handle, uint16_t level)
{
    if ((handle == NULL) || (!handle->initialized))
    {
        return false;
    }

    handle->gs[TLC5940_CH_EXT] = Tlc_Clamp12(level);
    return Tlc5940_Update(handle);
}

bool Tlc5940_SetAllOff(Tlc5940_Handle_t *handle)
{
    if ((handle == NULL) || (!handle->initialized))
    {
        return false;
    }

    memset(handle->gs, 0, sizeof(handle->gs));
    return Tlc5940_Update(handle);
}

uint16_t Tlc5940_GetChannel(const Tlc5940_Handle_t *handle, uint8_t channel)
{
    if ((handle == NULL) || (!handle->initialized) || (channel >= TLC5940_NUM_CHANNELS))
    {
        return 0U;
    }
    return handle->gs[channel];
}

bool Tlc5940_HasError(const Tlc5940_Handle_t *handle)
{
    if ((handle == NULL) || (!handle->initialized) || (handle->hw.read_xerr_fault == NULL))
    {
        return false;
    }
    return handle->hw.read_xerr_fault(handle->hw.ctx);
}

float Tlc5940_ComputeMaxCurrentMa(float r_iref_kohm)
{
    if (r_iref_kohm <= 0.0f)
    {
        return 0.0f;
    }
    return 39.1f / r_iref_kohm;
}

float Tlc5940_ComputeChannelCurrentMa(uint16_t gs_value, float r_iref_kohm)
{
    uint16_t clamped = Tlc_Clamp12(gs_value);
    return ((float)clamped / (float)TLC5940_MAX_GS) * Tlc5940_ComputeMaxCurrentMa(r_iref_kohm);
}

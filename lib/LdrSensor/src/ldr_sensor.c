/**
 * @file    ldr_sensor.c
 * @brief   Implementation of platform-independent LDR DMA filtering & math library.
 */

#include "ldr_sensor.h"

void Ldr_ConfigDefault(Ldr_Config_t *cfg)
{
    if (cfg == NULL)
    {
        return;
    }
    cfg->vref_v  = LDR_DEFAULT_VREF_V;
    cfg->r5_ohm  = LDR_DEFAULT_R5_OHM;
    cfg->adc_ref = LDR_DEFAULT_ADC_REF;
}

float Ldr_ComputeAverageAdc(const uint16_t *samples, size_t count)
{
    if ((samples == NULL) || (count == 0U))
    {
        return 0.0f;
    }

    uint32_t sum = 0U;
    for (size_t i = 0U; i < count; i++)
    {
        sum += (uint32_t)samples[i];
    }

    return (float)sum / (float)count;
}

float Ldr_AdcToVoltage(float adc_avg, float vref_v)
{
    if (adc_avg < 0.0f)
    {
        adc_avg = 0.0f;
    }
    else if (adc_avg > LDR_ADC_MAX_COUNTS)
    {
        adc_avg = LDR_ADC_MAX_COUNTS;
    }

    return (adc_avg / LDR_ADC_MAX_COUNTS) * vref_v;
}

float Ldr_VoltageToResistance(float v_ldr, float vref_v, float r5_ohm, bool *saturated_dark)
{
    if (saturated_dark != NULL)
    {
        *saturated_dark = false;
    }

    if (v_ldr <= 0.0f)
    {
        return 0.0f;
    }

    float denom = vref_v - v_ldr;
    if (denom <= 0.001f)
    {
        if (saturated_dark != NULL)
        {
            *saturated_dark = true;
        }
        return LDR_MAX_RESISTANCE_OHM;
    }

    float r_ldr = r5_ohm * (v_ldr / denom);
    if (r_ldr > LDR_MAX_RESISTANCE_OHM)
    {
        if (saturated_dark != NULL)
        {
            *saturated_dark = true;
        }
        return LDR_MAX_RESISTANCE_OHM;
    }

    return r_ldr;
}

float Ldr_ComputeRelativeBrightness(float adc_avg, float adc_ref)
{
    if (adc_ref <= 1.0f)
    {
        return 0.0f;
    }

    /* Divider: 3.3V -> R5 -> PA0 -> LDR -> GND
     * More light => lower R_LDR => lower V_LDR => lower ADC => higher brightness %. */
    float pct = (1.0f - (adc_avg / adc_ref)) * 100.0f;

    if (pct < 0.0f)
    {
        pct = 0.0f;
    }
    else if (pct > 100.0f)
    {
        pct = 100.0f;
    }

    return pct;
}

bool Ldr_ProcessBuffer(const Ldr_Config_t *cfg,
                       const uint16_t *samples,
                       size_t count,
                       Ldr_Measurement_t *out)
{
    if ((cfg == NULL) || (samples == NULL) || (count == 0U) || (out == NULL))
    {
        return false;
    }

    out->adc_avg        = Ldr_ComputeAverageAdc(samples, count);
    out->voltage_v      = Ldr_AdcToVoltage(out->adc_avg, cfg->vref_v);
    out->resistance_ohm = Ldr_VoltageToResistance(out->voltage_v,
                                                  cfg->vref_v,
                                                  cfg->r5_ohm,
                                                  &out->saturated_dark);
    out->brightness_pct = Ldr_ComputeRelativeBrightness(out->adc_avg, cfg->adc_ref);

    return true;
}

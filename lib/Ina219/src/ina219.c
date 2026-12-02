/**
 * @file    ina219.c
 * @brief   Platform-independent TI INA219 driver and PWM power computation.
 */

#include "ina219.h"
#include <math.h>

uint16_t INA219_ComputeCalibration(float i_lsb_a, float r_shunt_ohm)
{
    if ((i_lsb_a <= 0.0f) || (r_shunt_ohm <= 0.0f))
    {
        return 0U;
    }

    float cal_f = 0.04096f / (i_lsb_a * r_shunt_ohm);
    if (cal_f > 65534.0f)
    {
        cal_f = 65534.0f;
    }

    /* Bit 0 of Calibration register is always 0 (unused by INA219) */
    return (uint16_t)((uint32_t)cal_f & 0xFFFEU);
}

bool INA219_Write(Ina219_Handle_t *h, uint8_t reg, uint16_t val)
{
    if ((h == NULL) || (h->hw.i2c_write_reg16 == NULL))
    {
        return false;
    }
    return h->hw.i2c_write_reg16(h->hw.ctx, h->addr7, reg, val);
}

bool INA219_Read(Ina219_Handle_t *h, uint8_t reg, uint16_t *val)
{
    if ((h == NULL) || (h->hw.i2c_read_reg16 == NULL) || (val == NULL))
    {
        return false;
    }
    return h->hw.i2c_read_reg16(h->hw.ctx, h->addr7, reg, val);
}

bool INA219_Init(Ina219_Handle_t *h,
                 const Ina219_Hw_t *hw,
                 uint8_t addr7,
                 float r_shunt_ohm,
                 float i_lsb_a,
                 Ina219_Mode_t initial_mode)
{
    if ((h == NULL) || (hw == NULL) || (hw->i2c_write_reg16 == NULL) || (hw->i2c_read_reg16 == NULL))
    {
        return false;
    }

    h->hw          = *hw;
    h->addr7       = addr7;
    h->r_shunt_ohm = r_shunt_ohm;
    h->i_lsb_a     = i_lsb_a;
    h->cal_reg     = INA219_ComputeCalibration(i_lsb_a, r_shunt_ohm);
    h->mode        = initial_mode;
    h->initialized = true;

    if (!INA219_Write(h, INA219_REG_CALIB, h->cal_reg))
    {
        return false;
    }
    return INA219_SetMode(h, initial_mode);
}

bool INA219_SetMode(Ina219_Handle_t *h, Ina219_Mode_t mode)
{
    if ((h == NULL) || (!h->initialized))
    {
        return false;
    }

    uint16_t cfg = (mode == INA219_MODE_M1) ? INA219_CFG_M1 : INA219_CFG_M128;
    h->mode = mode;

    /* Ensure calibration register stays loaded as well */
    (void)INA219_Write(h, INA219_REG_CALIB, h->cal_reg);
    return INA219_Write(h, INA219_REG_CONFIG, cfg);
}

bool INA219_ReadAll(Ina219_Handle_t *h, Ina219_Reading_t *out)
{
    if ((h == NULL) || (!h->initialized) || (out == NULL))
    {
        return false;
    }

    uint16_t r_shunt = 0U, r_bus = 0U, r_power = 0U, r_curr = 0U;

    if (!INA219_Read(h, INA219_REG_SHUNT_V, &r_shunt)) return false;
    if (!INA219_Read(h, INA219_REG_BUS_V,   &r_bus))   return false;
    if (!INA219_Read(h, INA219_REG_POWER,   &r_power)) return false;
    if (!INA219_Read(h, INA219_REG_CURRENT, &r_curr))  return false;

    out->raw_shunt   = (int16_t)r_shunt;
    out->raw_bus     = r_bus;
    out->raw_power   = r_power;
    out->raw_current = (int16_t)r_curr;

    /* Shunt voltage: 10 uV / LSB = 0.01 mV / LSB */
    out->v_shunt_mv = (float)out->raw_shunt * 0.01f;

    /* Bus voltage: bits [15:3], 4 mV / LSB */
    out->v_bus_v = (float)((r_bus >> 3U) * 4U) * 0.001f;

    /* Current: signed 16-bit * I_LSB (A) * 1000 -> mA */
    out->current_ma = (float)out->raw_current * h->i_lsb_a * 1000.0f;

    /* Power register: unsigned 16-bit * (20 * I_LSB) (W) * 1000 -> mW */
    out->power_mw = (float)out->raw_power * (20.0f * h->i_lsb_a) * 1000.0f;

    return true;
}

void INA219_ComputePwmPower(uint16_t gs_val,
                            float i_med_ma,
                            float i0_ma,
                            float r_load_ohm,
                            Ina219_PwmPower_t *out)
{
    if (out == NULL)
    {
        return;
    }

    if (gs_val > 4095U)
    {
        gs_val = 4095U;
    }

    float d     = (float)gs_val / 4096.0f;
    float i0_a  = i0_ma * 0.001f;
    float im_a  = i_med_ma * 0.001f;

    out->duty_cycle = d;
    out->i_rms_ma   = sqrtf(d) * i0_ma;

    /* P_RL = I_med * I0 * R_L (mW) */
    out->p_rl_mw    = (im_a * i0_a * r_load_ohm) * 1000.0f;

    /* P_naiv = I_med^2 * R_L (mW) — underestimates by 1 / D */
    out->p_naiv_mw  = (im_a * im_a * r_load_ohm) * 1000.0f;

    /* P_teor = D * I0^2 * R_L (mW) */
    out->p_teor_mw  = (d * i0_a * i0_a * r_load_ohm) * 1000.0f;
}

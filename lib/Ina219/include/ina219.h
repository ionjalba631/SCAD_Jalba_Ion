/**
 * @file    ina219.h
 * @brief   Platform-independent TI INA219 I2C driver and PWM load power calculator.
 *
 * Stand 4 Hardware Defaults:
 *   - I2C 7-bit address: 0x40 (A0 = A1 = GND via R6, R7)
 *   - Shunt resistor R1: R010 = 0.010 Ohm (10 mOhm Kelvin 4-wire)
 *   - Load resistor R_L: 100 Ohm / 0.5 W, 1% on OUT4 (J1)
 *   - Nominal TLC5940 I0: 39.06 / 2.0 kOhm ≈ 19.53 mA
 *   - Chosen I_LSB: 0.1 mA (0.0001 A) => Cal = trunc(0.04096 / (0.0001 * 0.010)) = 40960
 */

#ifndef INA219_H
#define INA219_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define INA219_ADDR_7BIT_DEFAULT   0x40U

/* INA219 Register Map */
#define INA219_REG_CONFIG          0x00U
#define INA219_REG_SHUNT_V         0x01U
#define INA219_REG_BUS_V           0x02U
#define INA219_REG_POWER           0x03U
#define INA219_REG_CURRENT         0x04U
#define INA219_REG_CALIB           0x05U

/* Config Register (0x00) presets:
 *   BRNG = 0 (16 V FSR), PG = 00 (±40 mV / Gain 1), MODE = 111 (Shunt + Bus continuous)
 *   - M1:   BADC=0011, SADC=0011 (12-bit single conversion, ~532 us) -> 0x019F
 *   - M128: BADC=1111, SADC=1111 (12-bit 128-sample avg,  ~68.1 ms) -> 0x07FF */
#define INA219_CFG_M1              0x019FU
#define INA219_CFG_M128            0x07FFU

#define INA219_DEFAULT_RSH_OHM     0.010f   /* R1 = R010 = 10 mOhm */
#define INA219_DEFAULT_RL_OHM      100.0f   /* RL = 100 Ohm */
#define INA219_DEFAULT_I_LSB_A     0.0001f  /* 0.1 mA / LSB */
#define INA219_DEFAULT_I0_MA       19.53f   /* 39.06 / 2.0 kOhm */

typedef enum {
    INA219_MODE_M1   = 0,  /**< Single 12-bit conversion (~532 us) */
    INA219_MODE_M128 = 1   /**< 128-sample hardware averaging (~68.1 ms) */
} Ina219_Mode_t;

/** Platform-independent I2C register I/O callbacks (16-bit big-endian / MSB first) */
typedef struct {
    bool (*i2c_write_reg16)(void *ctx, uint8_t addr7, uint8_t reg, uint16_t value);
    bool (*i2c_read_reg16)(void *ctx, uint8_t addr7, uint8_t reg, uint16_t *value);
    void *ctx;
} Ina219_Hw_t;

typedef struct {
    Ina219_Hw_t   hw;
    uint8_t       addr7;
    float         r_shunt_ohm;
    float         i_lsb_a;
    uint16_t      cal_reg;
    Ina219_Mode_t mode;
    bool          initialized;
} Ina219_Handle_t;

/** Decoded sensor registers from INA219 */
typedef struct {
    int16_t  raw_shunt;
    uint16_t raw_bus;
    uint16_t raw_power;
    int16_t  raw_current;

    float    v_shunt_mv;   /**< Shunt voltage in mV (10 uV/LSB) */
    float    v_bus_v;      /**< Bus voltage on VIN- in V (4 mV/LSB) */
    float    current_ma;   /**< Current from reg 0x04 in mA */
    float    power_mw;     /**< Bus power from reg 0x03 in mW (20 * I_LSB) */
} Ina219_Reading_t;

/** PWM resistive load power analysis results */
typedef struct {
    float duty_cycle;      /**< D = GS / 4096 */
    float i_rms_ma;        /**< I_RMS = sqrt(D) * I0 (mA) */
    float p_rl_mw;         /**< Correct load power: P_RL = I_med * I0 * R_L (mW) */
    float p_naiv_mw;       /**< Naive power: P_naiv = I_med^2 * R_L (mW, underestimates by 1/D) */
    float p_teor_mw;       /**< Theoretical power: P_teor = D * I0^2 * R_L (mW) */
} Ina219_PwmPower_t;

/** Compute calibration register: Cal = trunc(0.04096 / (I_LSB * R_SH)) */
uint16_t INA219_ComputeCalibration(float i_lsb_a, float r_shunt_ohm);

/** Low-level 16-bit MSB-first register access */
bool INA219_Write(Ina219_Handle_t *h, uint8_t reg, uint16_t val);
bool INA219_Read(Ina219_Handle_t *h, uint8_t reg, uint16_t *val);

/** Initialize INA219, write calibration register (0x05) and initial config mode */
bool INA219_Init(Ina219_Handle_t *h,
                 const Ina219_Hw_t *hw,
                 uint8_t addr7,
                 float r_shunt_ohm,
                 float i_lsb_a,
                 Ina219_Mode_t initial_mode);

/** Switch between M1 (single 12-bit, ~532 us) and M128 (128-sample avg, ~68 ms) */
bool INA219_SetMode(Ina219_Handle_t *h, Ina219_Mode_t mode);

/** Read registers 0x01..0x04 and decode engineering values */
bool INA219_ReadAll(Ina219_Handle_t *h, Ina219_Reading_t *out);

/** Compute P_RL, P_naiv, P_teor, D, and I_RMS for a TLC5940 PWM resistive load */
void INA219_ComputePwmPower(uint16_t gs_val,
                            float i_med_ma,
                            float i0_ma,
                            float r_load_ohm,
                            Ina219_PwmPower_t *out);

#ifdef __cplusplus
}
#endif

#endif /* INA219_H */

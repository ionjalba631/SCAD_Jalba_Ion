/**
 * @file    ldr_sensor.h
 * @brief   Platform-independent LDR (photoresistor) signal processing library.
 *
 * Implements:
 *   1. DMA buffer averaging:       ADC_avg = (1 / N) * sum(ADC_i)
 *   2. ADC to voltage conversion:  V_LDR   = (ADC_avg / 4095.0) * 3.3 V
 *   3. LDR resistance calculation: R_LDR   = R5 * V_LDR / (3.3 - V_LDR), R5 = 1 kOhm
 *   4. Relative brightness (%):    L_rel   = (1 - ADC_avg / ADC_ref) * 100 %
 *
 * Voltage divider topology (Stand 4 / Breadboard):
 *   3.3V ---[ R5 = 1 kOhm ]---+---[ R_LDR ]--- GND
 *                             |
 *                         PA0 (ADC1_IN0)
 */

#ifndef LDR_SENSOR_H
#define LDR_SENSOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LDR_ADC_MAX_COUNTS       4095.0f
#define LDR_DEFAULT_VREF_V       3.3f
#define LDR_DEFAULT_R5_OHM       1000.0f     /* R5 = 1 kOhm */
#define LDR_DEFAULT_ADC_REF      4095.0f     /* Default full-scale dark reference */
#define LDR_MAX_RESISTANCE_OHM   1000000.0f  /* 1 MOhm clamp when V_LDR -> Vref */

/** Configuration parameters for the LDR voltage divider & reference */
typedef struct {
    float vref_v;   /**< ADC reference voltage (3.3 V on NUCLEO-G071RB) */
    float r5_ohm;   /**< Pull-up series resistor R5 in Ohms (1000.0 Ohm) */
    float adc_ref;  /**< Reference ADC value for relative brightness (default 4095.0) */
} Ldr_Config_t;

/** Filtered measurement output */
typedef struct {
    float adc_avg;          /**< Filtered average ADC count (0..4095) */
    float voltage_v;        /**< V_LDR in Volts (0..3.3 V) */
    float resistance_ohm;   /**< R_LDR in Ohms */
    float brightness_pct;   /**< Relative brightness level (0..100 %) */
    bool  saturated_dark;   /**< True when V_LDR approaches Vref (open/dark) */
} Ldr_Measurement_t;

/**
 * @brief Populate Ldr_Config_t with Lab 2 default constants (3.3 V, R5 = 1 kOhm, ref = 4095).
 */
void Ldr_ConfigDefault(Ldr_Config_t *cfg);

/**
 * @brief Compute arithmetic mean of an ADC DMA sample buffer:
 *        ADC_mediu = (1 / N) * sum_{i=1..N} ADC_i
 */
float Ldr_ComputeAverageAdc(const uint16_t *samples, size_t count);

/**
 * @brief Convert average 12-bit ADC value to voltage:
 *        V_LDR = (ADC_mediu / 4095.0) * Vref
 */
float Ldr_AdcToVoltage(float adc_avg, float vref_v);

/**
 * @brief Compute LDR resistance from V_LDR and series resistor R5:
 *        R_LDR = R5 * (V_LDR / (Vref - V_LDR))
 */
float Ldr_VoltageToResistance(float v_ldr, float vref_v, float r5_ohm, bool *saturated_dark);

/**
 * @brief Compute relative brightness percentage (0..100%) against reference ADC_ref:
 *        Brightness = (1 - ADC_mediu / ADC_ref) * 100%
 */
float Ldr_ComputeRelativeBrightness(float adc_avg, float adc_ref);

/**
 * @brief Run full DMA-buffer filtering and compute all LDR parameters.
 * @return true on success, false on invalid arguments.
 */
bool Ldr_ProcessBuffer(const Ldr_Config_t *cfg,
                       const uint16_t *samples,
                       size_t count,
                       Ldr_Measurement_t *out);

#ifdef __cplusplus
}
#endif

#endif /* LDR_SENSOR_H */

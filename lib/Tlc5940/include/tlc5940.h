/**
 * @file    tlc5940.h
 * @brief   Platform-independent 16-channel 12-bit PWM driver for TI TLC5940.
 *
 * Stand 4 LED channel mapping (Schematic_scad_stand_4, Sheet 2):
 *   - OUT0: D1 RGB - Blue  (P7)
 *   - OUT1: D1 RGB - Green (P8)
 *   - OUT2: D1 RGB - Red   (P9)
 *   - OUT3: LED1   - White power LED (P10)
 *   - OUT4: J1     - External optional LED (EXT_LED)
 */

#ifndef TLC5940_H
#define TLC5940_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TLC5940_NUM_CHANNELS       16U
#define TLC5940_FRAME_BYTES        24U     /* 16 channels x 12 bits = 192 bits */
#define TLC5940_MAX_GS             4095U   /* 12-bit grayscale max (0x0FFF) */
#define TLC5940_IREF_KOHM_DEFAULT  2.0f    /* R10 = 2 kOhm on Stand 4 */

/* Stand 4 output channel indices */
#define TLC5940_CH_BLUE            0U      /* OUT0 -> D1 Blue  */
#define TLC5940_CH_GREEN           1U      /* OUT1 -> D1 Green */
#define TLC5940_CH_RED             2U      /* OUT2 -> D1 Red   */
#define TLC5940_CH_WHITE           3U      /* OUT3 -> LED1 White */
#define TLC5940_CH_EXT             4U      /* OUT4 -> J1 External LED */

/** Hardware abstraction interface (implemented by STM32 HAL layer) */
typedef struct {
    /** Transmit 24-byte (192-bit) MSB-first grayscale frame over SPI */
    bool (*spi_transmit)(void *ctx, const uint8_t *data, size_t len);

    /** Trigger XLAT pulse safely while BLANK is HIGH (sync or via TIM3 ISR) */
    void (*request_latch)(void *ctx);

    /** Optional: returns true if XERR fault pin is active (LOW) */
    bool (*read_xerr_fault)(void *ctx);

    /** Opaque platform context pointer */
    void *ctx;
} Tlc5940_Hw_t;

/** TLC5940 driver instance handle */
typedef struct {
    Tlc5940_Hw_t hw;
    uint16_t     gs[TLC5940_NUM_CHANNELS];
    uint8_t      frame[TLC5940_FRAME_BYTES];
    bool         initialized;
} Tlc5940_Handle_t;

/**
 * @brief Initialize driver handle, zero all 16 channels, and push initial OFF frame.
 */
bool Tlc5940_Init(Tlc5940_Handle_t *handle, const Tlc5940_Hw_t *hw);

/**
 * @brief Pack 16 x 12-bit grayscale values into a 24-byte MSB-first SPI frame
 *        ordered OUT15 down to OUT0 per TLC5940 datasheet.
 */
void Tlc5940_PackFrame(const uint16_t gs[TLC5940_NUM_CHANNELS],
                       uint8_t frame[TLC5940_FRAME_BYTES]);

/**
 * @brief Set single channel grayscale value (clamped to 0..4095) in shadow buffer.
 *        Call Tlc5940_Update() to transmit and latch.
 */
bool Tlc5940_SetChannel(Tlc5940_Handle_t *handle, uint8_t channel, uint16_t value);

/**
 * @brief Pack, transmit over SPI, and latch all 16 channels into TLC5940.
 */
bool Tlc5940_Update(Tlc5940_Handle_t *handle);

/**
 * @brief High-level RGB LED (D1) control: sets OUT2 (R), OUT1 (G), OUT0 (B) and updates.
 */
bool Tlc5940_SetRGB(Tlc5940_Handle_t *handle, uint16_t r, uint16_t g, uint16_t b);

/**
 * @brief High-level White power LED (LED1) control: sets OUT3 and updates.
 */
bool Tlc5940_SetWhite(Tlc5940_Handle_t *handle, uint16_t level);

/**
 * @brief High-level External LED (OUT4 / J1) control and update.
 */
bool Tlc5940_SetExtLed(Tlc5940_Handle_t *handle, uint16_t level);

/**
 * @brief Turn all 16 channels OFF (0) and update immediately.
 */
bool Tlc5940_SetAllOff(Tlc5940_Handle_t *handle);

/**
 * @brief Read cached 12-bit grayscale value for a given channel (0..15).
 */
uint16_t Tlc5940_GetChannel(const Tlc5940_Handle_t *handle, uint8_t channel);

/**
 * @brief Return true if XERR fault line is active (LOW).
 */
bool Tlc5940_HasError(const Tlc5940_Handle_t *handle);

/**
 * @brief Compute nominal max channel current in mA: I_MAX ~= 39.1 / R_IREF(kOhm).
 */
float Tlc5940_ComputeMaxCurrentMa(float r_iref_kohm);

/**
 * @brief Compute effective average channel current in mA for a 12-bit GS value.
 */
float Tlc5940_ComputeChannelCurrentMa(uint16_t gs_value, float r_iref_kohm);

#ifdef __cplusplus
}
#endif

#endif /* TLC5940_H */

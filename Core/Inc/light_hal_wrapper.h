/**
 * @file    light_hal_wrapper.h
 * @brief   STM32G0 HAL wrapper connecting the platform-independent LightActuator
 *          library to STM32 HAL GPIO and SysTick primitives, plus debounced
 *          USER button helper.
 */

#ifndef LIGHT_HAL_WRAPPER_H
#define LIGHT_HAL_WRAPPER_H

#include "stm32g0xx_hal.h"
#include "light_actuator.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief STM32 GPIO context passed as opaque pointer to LightActuator callbacks.
 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} Light_Stm32GpioCtx_t;

/**
 * @brief Button press event detected by software-debounced HAL button wrapper.
 */
typedef enum {
    BTN_EVENT_NONE        = 0,
    BTN_EVENT_SHORT_PRESS = 1,
    BTN_EVENT_LONG_PRESS  = 2
} Button_Event_t;

/**
 * @brief Software-debounced STM32 GPIO button handle.
 */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    bool          active_low;
    uint32_t      debounce_ms;
    uint32_t      long_press_ms;

    bool          last_raw_pressed;
    bool          stable_pressed;
    bool          long_press_reported;
    uint32_t      last_change_ms;
    uint32_t      press_start_ms;
} Button_HAL_t;

/**
 * @brief Initialize a Light_Handle_t bound to an STM32 GPIO pin via STM32 HAL.
 *
 * @param handle        Pointer to LightActuator instance handle.
 * @param gpio_ctx      Pointer to persistent STM32 GPIO context struct (must outlive handle).
 * @param port          STM32 GPIO port (e.g. LIGHT_ACTUATOR_GPIO_Port / GPIOA).
 * @param pin           STM32 GPIO pin mask (e.g. LIGHT_ACTUATOR_Pin / GPIO_PIN_5).
 * @param polarity      LIGHT_POLARITY_ACTIVE_HIGH or LIGHT_POLARITY_ACTIVE_LOW.
 * @param initial_state Initial logical state (LIGHT_STATE_OFF or LIGHT_STATE_ON).
 * @return Light_Status_t
 */
Light_Status_t Light_HAL_Init(Light_Handle_t *handle,
                              Light_Stm32GpioCtx_t *gpio_ctx,
                              GPIO_TypeDef *port,
                              uint16_t pin,
                              Light_Polarity_t polarity,
                              Light_State_t initial_state);

/**
 * @brief Initialize a debounced STM32 HAL button wrapper.
 */
void Button_HAL_Init(Button_HAL_t *btn,
                     GPIO_TypeDef *port,
                     uint16_t pin,
                     bool active_low,
                     uint32_t debounce_ms,
                     uint32_t long_press_ms);

/**
 * @brief Poll and debounce the button; call periodically in the main loop.
 */
Button_Event_t Button_HAL_Update(Button_HAL_t *btn);

#ifdef __cplusplus
}
#endif

#endif /* LIGHT_HAL_WRAPPER_H */

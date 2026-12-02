/**
 * @file    light_hal_wrapper.c
 * @brief   STM32G0 HAL wrapper implementation for LightActuator and USER button.
 */

#include "light_hal_wrapper.h"

/* -------------------------------------------------------------------------- */
/* Private STM32 HAL callback implementations for Light_HwInterface_t         */
/* -------------------------------------------------------------------------- */

static void Stm32_Light_WritePin(void *ctx, bool level)
{
    Light_Stm32GpioCtx_t *gpio = (Light_Stm32GpioCtx_t *)ctx;
    if ((gpio != NULL) && (gpio->port != NULL))
    {
        HAL_GPIO_WritePin(gpio->port, gpio->pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

static bool Stm32_Light_ReadPin(void *ctx)
{
    Light_Stm32GpioCtx_t *gpio = (Light_Stm32GpioCtx_t *)ctx;
    if ((gpio != NULL) && (gpio->port != NULL))
    {
        return (HAL_GPIO_ReadPin(gpio->port, gpio->pin) == GPIO_PIN_SET);
    }
    return false;
}

static uint32_t Stm32_Light_GetTickMs(void *ctx)
{
    (void)ctx;
    return HAL_GetTick();
}

/* -------------------------------------------------------------------------- */
/* Public HAL wrapper API                                                     */
/* -------------------------------------------------------------------------- */

Light_Status_t Light_HAL_Init(Light_Handle_t *handle,
                              Light_Stm32GpioCtx_t *gpio_ctx,
                              GPIO_TypeDef *port,
                              uint16_t pin,
                              Light_Polarity_t polarity,
                              Light_State_t initial_state)
{
    if ((handle == NULL) || (gpio_ctx == NULL) || (port == NULL))
    {
        return LIGHT_ERR_NULL_PTR;
    }

    gpio_ctx->port = port;
    gpio_ctx->pin  = pin;

    Light_HwInterface_t hw_iface = {
        .write_pin   = Stm32_Light_WritePin,
        .read_pin    = Stm32_Light_ReadPin,
        .get_tick_ms = Stm32_Light_GetTickMs,
        .ctx         = gpio_ctx
    };

    return Light_Init(handle, &hw_iface, polarity, initial_state);
}

/* -------------------------------------------------------------------------- */
/* Debounced STM32 HAL Button Wrapper                                         */
/* -------------------------------------------------------------------------- */

static bool Button_ReadRawPressed(const Button_HAL_t *btn)
{
    GPIO_PinState pin_state = HAL_GPIO_ReadPin(btn->port, btn->pin);
    if (btn->active_low)
    {
        return (pin_state == GPIO_PIN_RESET);
    }
    return (pin_state == GPIO_PIN_SET);
}

void Button_HAL_Init(Button_HAL_t *btn,
                     GPIO_TypeDef *port,
                     uint16_t pin,
                     bool active_low,
                     uint32_t debounce_ms,
                     uint32_t long_press_ms)
{
    if ((btn == NULL) || (port == NULL))
    {
        return;
    }

    btn->port                = port;
    btn->pin                 = pin;
    btn->active_low          = active_low;
    btn->debounce_ms         = debounce_ms;
    btn->long_press_ms       = long_press_ms;
    btn->last_raw_pressed    = Button_ReadRawPressed(btn);
    btn->stable_pressed      = btn->last_raw_pressed;
    btn->long_press_reported = false;
    btn->last_change_ms      = HAL_GetTick();
    btn->press_start_ms      = btn->last_change_ms;
}

Button_Event_t Button_HAL_Update(Button_HAL_t *btn)
{
    if ((btn == NULL) || (btn->port == NULL))
    {
        return BTN_EVENT_NONE;
    }

    uint32_t now_ms     = HAL_GetTick();
    bool     raw_pressed = Button_ReadRawPressed(btn);

    if (raw_pressed != btn->last_raw_pressed)
    {
        btn->last_raw_pressed = raw_pressed;
        btn->last_change_ms   = now_ms;
    }

    if ((now_ms - btn->last_change_ms) >= btn->debounce_ms)
    {
        if (raw_pressed != btn->stable_pressed)
        {
            btn->stable_pressed = raw_pressed;

            if (btn->stable_pressed)
            {
                /* Button just became stably pressed */
                btn->press_start_ms      = now_ms;
                btn->long_press_reported = false;
            }
            else
            {
                /* Button released: report short press if long press was not triggered */
                if (!btn->long_press_reported)
                {
                    return BTN_EVENT_SHORT_PRESS;
                }
            }
        }
    }

    if (btn->stable_pressed && !btn->long_press_reported)
    {
        if ((now_ms - btn->press_start_ms) >= btn->long_press_ms)
        {
            btn->long_press_reported = true;
            return BTN_EVENT_LONG_PRESS;
        }
    }

    return BTN_EVENT_NONE;
}

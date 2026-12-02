/**
 * @file    light_actuator.c
 * @brief   Implementation of platform-independent ON/OFF Light Actuator library.
 */

#include "light_actuator.h"

/**
 * @brief Apply logical state to hardware pin while respecting configured polarity.
 */
static void Light_ApplyOutput(Light_Handle_t *handle, Light_State_t target_state, bool count_change)
{
    bool physical_level = (target_state == LIGHT_STATE_ON);
    if (handle->polarity == LIGHT_POLARITY_ACTIVE_LOW)
    {
        physical_level = !physical_level;
    }

    if (count_change && (handle->state != target_state))
    {
        handle->toggle_count++;
    }

    handle->state = target_state;
    handle->hw.write_pin(handle->hw.ctx, physical_level);
}

Light_Status_t Light_Init(Light_Handle_t *handle,
                          const Light_HwInterface_t *hw,
                          Light_Polarity_t polarity,
                          Light_State_t initial_state)
{
    if ((handle == NULL) || (hw == NULL) || (hw->write_pin == NULL))
    {
        return LIGHT_ERR_NULL_PTR;
    }

    if ((polarity != LIGHT_POLARITY_ACTIVE_HIGH) && (polarity != LIGHT_POLARITY_ACTIVE_LOW))
    {
        return LIGHT_ERR_INVALID;
    }

    if ((initial_state != LIGHT_STATE_OFF) && (initial_state != LIGHT_STATE_ON))
    {
        return LIGHT_ERR_INVALID;
    }

    handle->hw                   = *hw;
    handle->polarity             = polarity;
    handle->state                = initial_state;
    handle->initialized          = true;
    handle->toggle_count         = 0U;

    handle->pulse_active         = false;
    handle->pulse_start_ms       = 0U;
    handle->pulse_duration_ms    = 0U;

    handle->cycle_active         = false;
    handle->cycle_last_switch_ms = 0U;
    handle->cycle_on_ms          = 0U;
    handle->cycle_off_ms         = 0U;

    Light_ApplyOutput(handle, initial_state, false);
    return LIGHT_OK;
}

Light_Status_t Light_SetState(Light_Handle_t *handle, Light_State_t state)
{
    if (handle == NULL)
    {
        return LIGHT_ERR_NULL_PTR;
    }
    if (!handle->initialized)
    {
        return LIGHT_ERR_NOT_INIT;
    }
    if ((state != LIGHT_STATE_OFF) && (state != LIGHT_STATE_ON))
    {
        return LIGHT_ERR_INVALID;
    }

    /* Direct manual command overrides any running open-loop pulse/cycle */
    handle->pulse_active = false;
    handle->cycle_active = false;

    Light_ApplyOutput(handle, state, true);
    return LIGHT_OK;
}

Light_Status_t Light_TurnOn(Light_Handle_t *handle)
{
    return Light_SetState(handle, LIGHT_STATE_ON);
}

Light_Status_t Light_TurnOff(Light_Handle_t *handle)
{
    return Light_SetState(handle, LIGHT_STATE_OFF);
}

Light_Status_t Light_Toggle(Light_Handle_t *handle)
{
    if (handle == NULL)
    {
        return LIGHT_ERR_NULL_PTR;
    }
    if (!handle->initialized)
    {
        return LIGHT_ERR_NOT_INIT;
    }

    Light_State_t next_state = (handle->state == LIGHT_STATE_ON)
                                   ? LIGHT_STATE_OFF
                                   : LIGHT_STATE_ON;
    return Light_SetState(handle, next_state);
}

Light_State_t Light_GetState(const Light_Handle_t *handle)
{
    if ((handle == NULL) || (!handle->initialized))
    {
        return LIGHT_STATE_OFF;
    }
    return handle->state;
}

bool Light_IsOn(const Light_Handle_t *handle)
{
    return (Light_GetState(handle) == LIGHT_STATE_ON);
}

uint32_t Light_GetToggleCount(const Light_Handle_t *handle)
{
    if ((handle == NULL) || (!handle->initialized))
    {
        return 0U;
    }
    return handle->toggle_count;
}

Light_Status_t Light_PulseOn(Light_Handle_t *handle, uint32_t duration_ms)
{
    if (handle == NULL)
    {
        return LIGHT_ERR_NULL_PTR;
    }
    if (!handle->initialized)
    {
        return LIGHT_ERR_NOT_INIT;
    }
    if (handle->hw.get_tick_ms == NULL)
    {
        return LIGHT_ERR_NO_TICK;
    }
    if (duration_ms == 0U)
    {
        return LIGHT_ERR_INVALID;
    }

    handle->cycle_active      = false;
    handle->pulse_active      = true;
    handle->pulse_start_ms    = handle->hw.get_tick_ms(handle->hw.ctx);
    handle->pulse_duration_ms = duration_ms;

    Light_ApplyOutput(handle, LIGHT_STATE_ON, true);
    return LIGHT_OK;
}

Light_Status_t Light_StartAutoCycle(Light_Handle_t *handle,
                                    uint32_t on_ms,
                                    uint32_t off_ms)
{
    if (handle == NULL)
    {
        return LIGHT_ERR_NULL_PTR;
    }
    if (!handle->initialized)
    {
        return LIGHT_ERR_NOT_INIT;
    }
    if (handle->hw.get_tick_ms == NULL)
    {
        return LIGHT_ERR_NO_TICK;
    }
    if ((on_ms == 0U) || (off_ms == 0U))
    {
        return LIGHT_ERR_INVALID;
    }

    handle->pulse_active         = false;
    handle->cycle_active         = true;
    handle->cycle_on_ms          = on_ms;
    handle->cycle_off_ms         = off_ms;
    handle->cycle_last_switch_ms = handle->hw.get_tick_ms(handle->hw.ctx);

    Light_ApplyOutput(handle, LIGHT_STATE_ON, true);
    return LIGHT_OK;
}

Light_Status_t Light_StopAutoCycle(Light_Handle_t *handle)
{
    if (handle == NULL)
    {
        return LIGHT_ERR_NULL_PTR;
    }
    if (!handle->initialized)
    {
        return LIGHT_ERR_NOT_INIT;
    }

    handle->cycle_active = false;
    Light_ApplyOutput(handle, LIGHT_STATE_OFF, true);
    return LIGHT_OK;
}

bool Light_IsAutoCycleActive(const Light_Handle_t *handle)
{
    if ((handle == NULL) || (!handle->initialized))
    {
        return false;
    }
    return handle->cycle_active;
}

Light_Status_t Light_Update(Light_Handle_t *handle)
{
    if (handle == NULL)
    {
        return LIGHT_ERR_NULL_PTR;
    }
    if (!handle->initialized)
    {
        return LIGHT_ERR_NOT_INIT;
    }
    if (!handle->pulse_active && !handle->cycle_active)
    {
        return LIGHT_OK;
    }
    if (handle->hw.get_tick_ms == NULL)
    {
        return LIGHT_ERR_NO_TICK;
    }

    uint32_t now_ms = handle->hw.get_tick_ms(handle->hw.ctx);

    if (handle->pulse_active)
    {
        /* Unsigned subtraction handles uint32_t tick wrap-around safely */
        if ((now_ms - handle->pulse_start_ms) >= handle->pulse_duration_ms)
        {
            handle->pulse_active = false;
            Light_ApplyOutput(handle, LIGHT_STATE_OFF, true);
        }
    }
    else if (handle->cycle_active)
    {
        uint32_t period_ms = (handle->state == LIGHT_STATE_ON)
                                 ? handle->cycle_on_ms
                                 : handle->cycle_off_ms;

        if ((now_ms - handle->cycle_last_switch_ms) >= period_ms)
        {
            handle->cycle_last_switch_ms = now_ms;
            Light_State_t next_state = (handle->state == LIGHT_STATE_ON)
                                           ? LIGHT_STATE_OFF
                                           : LIGHT_STATE_ON;
            Light_ApplyOutput(handle, next_state, true);
        }
    }

    return LIGHT_OK;
}

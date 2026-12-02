/**
 * @file    light_actuator.h
 * @brief   Platform-independent ON/OFF open-loop Light Actuator library.
 *
 * This library has ZERO dependencies on STM32 or any vendor HAL.
 * All hardware interactions are injected via Light_HwInterface_t callbacks
 * (Dependency Inversion / Hardware Abstraction Layer wrapper pattern).
 */

#ifndef LIGHT_ACTUATOR_H
#define LIGHT_ACTUATOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Logical state of the light actuator */
typedef enum {
    LIGHT_STATE_OFF = 0,
    LIGHT_STATE_ON  = 1
} Light_State_t;

/** Electrical polarity of the output pin driving the light/relay/LED */
typedef enum {
    LIGHT_POLARITY_ACTIVE_HIGH = 0, /**< Logical ON -> Physical HIGH */
    LIGHT_POLARITY_ACTIVE_LOW  = 1  /**< Logical ON -> Physical LOW  */
} Light_Polarity_t;

/** Library operation return codes */
typedef enum {
    LIGHT_OK            =  0,
    LIGHT_ERR_NULL_PTR  = -1,
    LIGHT_ERR_NOT_INIT  = -2,
    LIGHT_ERR_NO_TICK   = -3,
    LIGHT_ERR_INVALID   = -4
} Light_Status_t;

/**
 * @brief Hardware abstraction interface (implemented by platform HAL wrapper).
 */
typedef struct {
    /** Mandatory: drives physical GPIO level (true = HIGH, false = LOW). */
    void (*write_pin)(void *ctx, bool level);

    /** Optional: reads back physical GPIO level (may be NULL). */
    bool (*read_pin)(void *ctx);

    /** Optional: returns monotonic uptime in milliseconds (required for timed pulse/auto-cycle). */
    uint32_t (*get_tick_ms)(void *ctx);

    /** Opaque platform-specific context pointer (e.g., GPIO port + pin struct). */
    void *ctx;
} Light_HwInterface_t;

/**
 * @brief Light actuator instance handle.
 */
typedef struct {
    Light_HwInterface_t hw;
    Light_Polarity_t    polarity;
    Light_State_t       state;
    bool                initialized;
    uint32_t            toggle_count;

    /* Open-loop timed pulse state */
    bool                pulse_active;
    uint32_t            pulse_start_ms;
    uint32_t            pulse_duration_ms;

    /* Open-loop periodic ON/OFF cycle state */
    bool                cycle_active;
    uint32_t            cycle_last_switch_ms;
    uint32_t            cycle_on_ms;
    uint32_t            cycle_off_ms;
} Light_Handle_t;

/**
 * @brief Initialize a light actuator instance and apply its initial state.
 */
Light_Status_t Light_Init(Light_Handle_t *handle,
                          const Light_HwInterface_t *hw,
                          Light_Polarity_t polarity,
                          Light_State_t initial_state);

/**
 * @brief Turn the light actuator ON (cancels active timed pulse/cycle).
 */
Light_Status_t Light_TurnOn(Light_Handle_t *handle);

/**
 * @brief Turn the light actuator OFF (cancels active timed pulse/cycle).
 */
Light_Status_t Light_TurnOff(Light_Handle_t *handle);

/**
 * @brief Set the light actuator to a specific logical state (ON or OFF).
 */
Light_Status_t Light_SetState(Light_Handle_t *handle, Light_State_t state);

/**
 * @brief Toggle the light actuator between ON and OFF.
 */
Light_Status_t Light_Toggle(Light_Handle_t *handle);

/**
 * @brief Return the current logical state of the light actuator.
 */
Light_State_t Light_GetState(const Light_Handle_t *handle);

/**
 * @brief Convenience helper returning true if the light is currently ON.
 */
bool Light_IsOn(const Light_Handle_t *handle);

/**
 * @brief Return the number of ON/OFF state transitions since initialization.
 */
uint32_t Light_GetToggleCount(const Light_Handle_t *handle);

/**
 * @brief Start a non-blocking open-loop ON pulse for duration_ms milliseconds.
 *        Requires hw.get_tick_ms != NULL and periodic calls to Light_Update().
 */
Light_Status_t Light_PulseOn(Light_Handle_t *handle, uint32_t duration_ms);

/**
 * @brief Start a non-blocking open-loop periodic ON/OFF cycle.
 *        Requires hw.get_tick_ms != NULL and periodic calls to Light_Update().
 */
Light_Status_t Light_StartAutoCycle(Light_Handle_t *handle,
                                    uint32_t on_ms,
                                    uint32_t off_ms);

/**
 * @brief Stop an active open-loop periodic cycle and turn the light OFF.
 */
Light_Status_t Light_StopAutoCycle(Light_Handle_t *handle);

/**
 * @brief Check if an open-loop periodic auto-cycle is currently active.
 */
bool Light_IsAutoCycleActive(const Light_Handle_t *handle);

/**
 * @brief Non-blocking update routine for timed open-loop operations (pulse / cycle).
 *        Call repeatedly inside the main application loop.
 */
Light_Status_t Light_Update(Light_Handle_t *handle);

#ifdef __cplusplus
}
#endif

#endif /* LIGHT_ACTUATOR_H */

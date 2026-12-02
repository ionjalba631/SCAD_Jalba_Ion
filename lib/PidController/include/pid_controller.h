/**
 * @file    pid_controller.h
 * @brief   Platform-independent discrete positional PID controller:
 *          - Filtered derivative on measurement (no setpoint kick)
 *          - Conditional integration anti-windup (clamping, toggleable AW1/AW0)
 *          - Bumpless Manual -> Auto transfer
 *          - Integral of Absolute Error (IAE = sum(|e[k]| * Ts))
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Gains & timing */
    float kp;
    float ki;
    float kd;
    float ts_s;       /**< Sampling period Ts in seconds (e.g. 0.010 s = 10 ms) */
    float tf_s;       /**< Derivative 1st-order filter time constant Tf in seconds */

    /* Output limits */
    float u_min;      /**< Minimum actuator command (0.0) */
    float u_max;      /**< Maximum actuator command (4095.0) */

    /* Anti-windup enable flag (AW1 = true, AW0 = false) */
    bool  aw_enabled;

    /* Internal state & telemetry */
    float p_term;
    float i_term;
    float d_term;
    float last_error;
    float last_u;
    float prev_y;
    float iae;
    bool  first_run;
} Pid_Controller_t;

/** Initialize PID controller with gains, sample period Ts (s), Tf (s), and output limits */
void PID_Init(Pid_Controller_t *pid,
              float kp,
              float ki,
              float kd,
              float ts_s,
              float tf_s,
              float u_min,
              float u_max);

/** Reset integrator, derivative filter state, and IAE metric */
void PID_Reset(Pid_Controller_t *pid);

/** Bumpless transition from Manual to Auto: initializes I = current_u, prev_y = current_y */
void PID_BumplessInit(Pid_Controller_t *pid, float current_u, float current_y);

/** Update sampling period Ts (s) and ensure safe derivative filter constant Tf >= 3*Ts */
void PID_SetSampleTime(Pid_Controller_t *pid, float ts_s);

/** Enable/disable conditional-integration anti-windup (AW1 / AW0) */
void PID_SetAntiWindup(Pid_Controller_t *pid, bool enabled);

/** Execute one discrete PID iteration and return saturated output u[k] in [u_min, u_max] */
float PID_Update(Pid_Controller_t *pid, float setpoint_r, float measured_y);

/** Convenience helper returning rounded 12-bit integer command 0..4095 */
uint16_t PID_UpdateU12(Pid_Controller_t *pid, float setpoint_r, float measured_y);

#ifdef __cplusplus
}
#endif

#endif /* PID_CONTROLLER_H */

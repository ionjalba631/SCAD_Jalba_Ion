/**
 * @file    pid_controller.c
 * @brief   Implementation of discrete PID controller with filtered derivative
 *          on measurement, conditional-integration anti-windup, and IAE.
 */

#include "pid_controller.h"
#include <math.h>
#include <stddef.h>

static float Pid_Clamp(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void PID_Init(Pid_Controller_t *pid,
              float kp,
              float ki,
              float kd,
              float ts_s,
              float tf_s,
              float u_min,
              float u_max)
{
    if (pid == NULL) return;

    pid->kp         = kp;
    pid->ki         = ki;
    pid->kd         = kd;
    pid->ts_s       = (ts_s > 1e-4f) ? ts_s : 0.01f;
    pid->tf_s       = (tf_s >= (2.0f * pid->ts_s)) ? tf_s : (3.0f * pid->ts_s);
    pid->u_min      = u_min;
    pid->u_max      = u_max;
    pid->aw_enabled = true;

    PID_Reset(pid);
}

void PID_Reset(Pid_Controller_t *pid)
{
    if (pid == NULL) return;

    pid->p_term     = 0.0f;
    pid->i_term     = 0.0f;
    pid->d_term     = 0.0f;
    pid->last_error = 0.0f;
    pid->last_u     = 0.0f;
    pid->prev_y     = 0.0f;
    pid->iae        = 0.0f;
    pid->first_run  = true;
}

void PID_BumplessInit(Pid_Controller_t *pid, float current_u, float current_y)
{
    if (pid == NULL) return;

    pid->i_term    = Pid_Clamp(current_u, pid->u_min, pid->u_max);
    pid->d_term    = 0.0f;
    pid->p_term    = 0.0f;
    pid->last_u    = pid->i_term;
    pid->prev_y    = current_y;
    pid->first_run = false;
}

void PID_SetSampleTime(Pid_Controller_t *pid, float ts_s)
{
    if ((pid == NULL) || (ts_s <= 1e-4f)) return;

    pid->ts_s = ts_s;
    if (pid->tf_s < (2.0f * ts_s))
    {
        pid->tf_s = 3.0f * ts_s;
    }
}

void PID_SetAntiWindup(Pid_Controller_t *pid, bool enabled)
{
    if (pid == NULL) return;
    pid->aw_enabled = enabled;
}

float PID_Update(Pid_Controller_t *pid, float setpoint_r, float measured_y)
{
    if (pid == NULL) return 0.0f;

    float e = setpoint_r - measured_y;
    pid->last_error = e;

    /* Accumulate Integral of Absolute Error: IAE = sum(|e[k]| * Ts) */
    pid->iae += fabsf(e) * pid->ts_s;

    /* Proportional term: P[k] = Kp * e[k] */
    float p = pid->kp * e;
    pid->p_term = p;

    /* Derivative on measurement with 1st-order filter Tf:
     *   D[k] = (Tf / (Tf + Ts)) * D[k-1] - (Kd / (Tf + Ts)) * (y[k] - y[k-1]) */
    float d = 0.0f;
    if (pid->first_run)
    {
        pid->prev_y    = measured_y;
        pid->first_run = false;
        d              = 0.0f;
    }
    else
    {
        float denom = pid->tf_s + pid->ts_s;
        if (denom > 1e-6f)
        {
            d = (pid->tf_s / denom) * pid->d_term
                - (pid->kd / denom) * (measured_y - pid->prev_y);
        }
        pid->prev_y = measured_y;
    }
    pid->d_term = d;

    /* Candidate integral term: I_cand = I[k-1] + Ki * Ts * e[k] */
    float i_cand  = pid->i_term + (pid->ki * pid->ts_s * e);
    float u_unsat = p + i_cand + d;
    float u_sat   = Pid_Clamp(u_unsat, pid->u_min, pid->u_max);

    /* Conditional integration anti-windup (clamping):
     * Freeze integrator if output is saturated AND error pushes deeper into saturation. */
    bool sat_high_push = (u_unsat > pid->u_max) && (e > 0.0f);
    bool sat_low_push  = (u_unsat < pid->u_min) && (e < 0.0f);

    if (pid->aw_enabled && (sat_high_push || sat_low_push))
    {
        /* Keep previous I[k-1] */
        u_sat = Pid_Clamp(p + pid->i_term + d, pid->u_min, pid->u_max);
    }
    else
    {
        pid->i_term = i_cand;
    }

    pid->last_u = u_sat;
    return u_sat;
}

uint16_t PID_UpdateU12(Pid_Controller_t *pid, float setpoint_r, float measured_y)
{
    float u = PID_Update(pid, setpoint_r, measured_y);
    if (u <= 0.0f) return 0U;
    if (u >= 4095.0f) return 4095U;
    return (uint16_t)(u + 0.5f);
}

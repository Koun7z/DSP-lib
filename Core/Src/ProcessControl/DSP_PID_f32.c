#include "DSP_PID.h"
#include "DSP_Utils.h"

#include <float.h>

static inline void pid_internal_default(DSP_PID_Instance_f32* pid)
{
    pid->K_sp_ratio = 1.0f;
    pid->D_sp_ratio = 1.0f;
    pid->int_rst_t  = 0.0f;
    pid->out_max     = FLT_MAX;
    pid->out_min     = -FLT_MAX;

    pid->_prev_pv        = 0.0f;
    pid->_prev_sp        = 0.0f;
    pid->_prev_diff      = 0.0f;
    pid->_integral_state = 0.0f;
}

void DSP_PID_InitStd_f32(DSP_PID_Instance_f32* pid, float Kp, float Ti, float Td, float N, float Ts)
{
    pid_internal_default(pid);
    DSP_PID_SetGainsStd_f32(pid, Kp, Ti, Td, N, Ts);
}


void DSP_PID_InitParallel_f32(DSP_PID_Instance_f32* pid, float Kp, float Ki, float Kd, float N, float Ts)
{
    pid_internal_default(pid);
    DSP_PID_SetGainsParallel_f32(pid, Kp, Ki, Kd, N, Ts);
}

float DSP_PID_Update_f32(DSP_PID_Instance_f32* pid, const float sp, const float pv)
{
    // P
    float out = pid->K * (pid->K_sp_ratio * sp - pv);

    // D
    const float diff = pid->Kd[0] * pid->_prev_diff
                     - pid->Kd[1] * (pv - pid->_prev_pv - pid->D_sp_ratio * (sp - pid->_prev_sp));

    // I
    pid->_integral_state += pid->Ki * (sp - pv);

    out                += diff + pid->_integral_state;
    const float out_lim = DSP_Clamp_f32(out, pid->out_min, pid->out_max);

    // Anti-windup using back-calculation method
    pid->_integral_state -= pid->int_rst_t * (out - out_lim);

    pid->_prev_pv   = pv;
    pid->_prev_sp   = sp;
    pid->_prev_diff = diff;

    return out_lim;
}

void DSP_PID_SetGainsStd_f32(DSP_PID_Instance_f32* pid, float Kp, float Ti, float Td, float N, float Ts)
{
    pid->K = Kp;
    if(N == 0.0f)
    {
        pid->Kd[0] = 0.0f;
        pid->Kd[1] = Kp * Td / Ts;
    }
    else
    {
        pid->Kd[0] = Td / (Td + N * Ts);
        pid->Kd[1] = Kp * N * pid->Kd[0];
    }

    pid->Ki = Ti != 0 ? (Kp * Ts / Ti) : 0.0f;
}

void DSP_PID_SetGainsParallel_f32(DSP_PID_Instance_f32* pid, float Kp, float Ki, float Kd, float N, float Ts)
{
    pid->K = Kp;
    if(N == 0.0f)
    {
        pid->Kd[0] = 0.0f;
        pid->Kd[1] = Kd / Ts;
    }
    else
    {
        pid->Kd[0] = Kd / (Kd + N * Ts);
        pid->Kd[1] = N * pid->Kd[0];
    }

    pid->Ki = Ki * Ts;
}

void DSP_PID_SetSaturation_f32(DSP_PID_Instance_f32* pid, float min, float max, float Tt, float Ts)
{
    pid->int_rst_t = Tt == 0.0f ? 0.0f : Ts / Tt;
    pid->out_max    = max;
    pid->out_min    = min;
}

void DSP_PID_SetProportionalRatio_f32(DSP_PID_Instance_f32* pid, float ratio)
{
    pid->K_sp_ratio = DSP_Clamp_f32(ratio, 0.0f, 1.0f);
}
void DSP_PID_SetDifferentialRatio_f32(DSP_PID_Instance_f32* pid, float ratio)
{
    pid->D_sp_ratio = DSP_Clamp_f32(ratio, 0.0f, 1.0f);
}

void DSP_PID_Reset_f32(DSP_PID_Instance_f32* pid)
{
    pid->_integral_state = 0.0f;
}
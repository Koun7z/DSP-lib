#include "DSP_PID.h"
#include "DSP_Utils.h"

#include <float.h>

static inline void pid_internal_default(DSP_PID_Instance_f64* pid)
{
    pid->K_sp_ratio = 1.0;
    pid->D_sp_ratio = 1.0;
    pid->int_rst_t  = 0.0;
    pid->out_max     = DBL_MAX;
    pid->out_min     = -DBL_MAX;

    pid->_prev_pv        = 0.0;
    pid->_prev_sp        = 0.0;
    pid->_prev_diff      = 0.0;
    pid->_integral_state = 0.0;
}

void DSP_PID_InitStd_f64(DSP_PID_Instance_f64* pid, double Kp, double Ti, double Td, double N, double Ts)
{
    pid_internal_default(pid);
    DSP_PID_SetGainsStd_f64(pid, Kp, Ti, Td, N, Ts);
}


void DSP_PID_InitParallel_f64(DSP_PID_Instance_f64* pid, double Kp, double Ki, double Kd, double N, double Ts)
{
    pid_internal_default(pid);
    DSP_PID_SetGainsParallel_f64(pid, Kp, Ki, Kd, N, Ts);
}

double DSP_PID_Update_f64(DSP_PID_Instance_f64* pid, double sp, double pv)
{
    // P
    double out = pid->K * (pid->K_sp_ratio * sp - pv);

    // D
    const double diff = pid->Kd[0] * pid->_prev_diff
                      - pid->Kd[1] * (pv - pid->_prev_pv - pid->D_sp_ratio * (sp - pid->_prev_sp));

    // I
    pid->_integral_state += pid->Ki * (sp - pv);

    out                 += diff + pid->_integral_state;
    const double out_lim = DSP_Clamp_f64(out, pid->out_min, pid->out_max);

    // Anti-windup using back-calculation method
    pid->_integral_state -= pid->int_rst_t * (out - out_lim);

    pid->_prev_pv   = pv;
    pid->_prev_sp   = sp;
    pid->_prev_diff = diff;

    return out_lim;
}

void DSP_PID_SetGainsStd_f64(DSP_PID_Instance_f64* pid, double Kp, double Ti, double Td, double N, double Ts)
{
    pid->K = Kp;
    if(N == 0.0)
    {
        pid->Kd[0] = 0.0;
        pid->Kd[1] = Kp * Td / Ts;
    }
    else
    {
        pid->Kd[0] = Td / (Td + N * Ts);
        pid->Kd[1] = Kp * N * pid->Kd[0];
    }

    pid->Ki = Ti != 0 ? (Kp * Ts / Ti) : 0.0;
}

void DSP_PID_SetGainsParallel_f64(DSP_PID_Instance_f64* pid, double Kp, double Ki, double Kd, double N, double Ts)
{
    pid->K = Kp;
    if(N == 0.0)
    {
        pid->Kd[0] = 0.0;
        pid->Kd[1] = Kd / Ts;
    }
    else
    {
        pid->Kd[0] = Kd / (Kd + N * Ts);
        pid->Kd[1] = N * pid->Kd[0];
    }

    pid->Ki = Ki * Ts;
}

void DSP_PID_SetSaturation_f64(DSP_PID_Instance_f64* pid, double min, double max, double Tt, double Ts)
{
    pid->int_rst_t = Tt == 0.0 ? 0.0 : Ts / Tt;
    pid->out_max    = max;
    pid->out_min    = min;
}

void DSP_PID_SetProportionalRatio_f64(DSP_PID_Instance_f64* pid, double ratio)
{
    pid->K_sp_ratio = DSP_Clamp_f64(ratio, 0.0, 1.0);
}
void DSP_PID_SetDifferentialRatio_f64(DSP_PID_Instance_f64* pid, double ratio)
{
    pid->D_sp_ratio = DSP_Clamp_f64(ratio, 0.0, 1.0);
}

void DSP_PID_Reset_f64(DSP_PID_Instance_f64* pid)
{
    pid->_integral_state = 0.0;
}
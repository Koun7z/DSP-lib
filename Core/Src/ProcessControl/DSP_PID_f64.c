#include "DSP_PID.h"
#include "DSP_Utils.h"

#include <float.h>

static inline void pid_internal_default(DSP_PID_Instance_f64* pid)
{
    pid->K_SP_Ratio = 1.0;
    pid->D_SP_Ratio = 1.0;
    pid->Int_Rst_T  = 0.0;
    pid->OutMax     = DBL_MAX;
    pid->OutMin     = -DBL_MAX;

    pid->_prevPV        = 0.0;
    pid->_prevSP        = 0.0;
    pid->_prevDiff      = 0.0;
    pid->_integralState = 0.0;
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
    double out = pid->K * (pid->K_SP_Ratio * sp - pv);

    // D
    const double diff = pid->Kd[0] * pid->_prevDiff
                      - pid->Kd[1] * (pv - pid->_prevPV - pid->D_SP_Ratio * (sp - pid->_prevSP));

    // I
    pid->_integralState += pid->Ki * (sp - pv);

    out                 += diff + pid->_integralState;
    const double out_lim = DSP_Clamp_f64(out, pid->OutMin, pid->OutMax);

    // Anti-windup using back-calculation method
    pid->_integralState -= pid->Int_Rst_T * (out - out_lim);

    pid->_prevPV   = pv;
    pid->_prevSP   = sp;
    pid->_prevDiff = diff;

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
    pid->Int_Rst_T = Tt == 0.0 ? 0.0 : Ts / Tt;
    pid->OutMax    = max;
    pid->OutMin    = min;
}

void DSP_PID_SetProportionalRatio_f64(DSP_PID_Instance_f64* pid, double ratio)
{
    pid->K_SP_Ratio = DSP_Clamp_f64(ratio, 0.0, 1.0);
}
void DSP_PID_SetDifferentialRatio_f64(DSP_PID_Instance_f64* pid, double ratio)
{
    pid->D_SP_Ratio = DSP_Clamp_f64(ratio, 0.0, 1.0);
}

void DSP_PID_Reset_f64(DSP_PID_Instance_f64* pid)
{
    pid->_integralState = 0.0;
}
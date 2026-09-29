#include "DSP_PID.h"
#include "DSP_Utils.h"

#include <float.h>

static inline void pid_internal_default(DSP_PID_Instance_f32* pid)
{
    pid->K_SP_Ratio = 1.0f;
    pid->D_SP_Ratio = 1.0f;
    pid->Int_Rst_T  = 0.0f;
    pid->OutMax     = FLT_MAX;
    pid->OutMin     = -FLT_MAX;

    pid->_prevPV        = 0.0f;
    pid->_prevSP        = 0.0f;
    pid->_prevDiff      = 0.0f;
    pid->_integralState = 0.0f;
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
    float out = pid->K * (pid->K_SP_Ratio * sp - pv);

    // D
    const float diff = pid->Kd[0] * pid->_prevDiff
                     - pid->Kd[1] * (pv - pid->_prevPV - pid->D_SP_Ratio * (sp - pid->_prevSP));

    // I
    pid->_integralState += pid->Ki * (sp - pv);

    out                += diff + pid->_integralState;
    const float out_lim = DSP_Clamp_f32(out, pid->OutMin, pid->OutMax);

    // Anti-windup using back-calculation method
    pid->_integralState -= pid->Int_Rst_T * (out - out_lim);

    pid->_prevPV   = pv;
    pid->_prevSP   = sp;
    pid->_prevDiff = diff;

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
    pid->Int_Rst_T = Tt == 0.0f ? 0.0f : Ts / Tt;
    pid->OutMax    = max;
    pid->OutMin    = min;
}

void DSP_PID_SetProportionalRatio_f32(DSP_PID_Instance_f32* pid, float ratio)
{
    pid->K_SP_Ratio = DSP_Clamp_f32(ratio, 0.0f, 1.0f);
}
void DSP_PID_SetDifferentialRatio_f32(DSP_PID_Instance_f32* pid, float ratio)
{
    pid->D_SP_Ratio = DSP_Clamp_f32(ratio, 0.0f, 1.0f);
}

void DSP_PID_Reset_f32(DSP_PID_Instance_f32* pid)
{
    pid->_integralState = 0.0f;
}
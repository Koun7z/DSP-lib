//
// Created by pwoli on 28.04.2025.
//

#include "DSP_PID.h"

void DSP_SimplePID_Init_f32(DSP_SimplePID_Instance_f32* regulator,
                            const float Kp,
                            const float Ti,
                            const float Td,
                            const float Ts)
{
    const float Ki = (Ti != 0.0f) ? Kp / Ti : 0.0f;
    const float Kd = Kp * Td;

    // PID coeffs
    regulator->_a[0] = Kp + Ki * Ts + Kd / Ts;
    regulator->_a[1] = -Kp - 2 * Kd / Ts;
    regulator->_a[2] = Kd / Ts;

    // Zero out the past samples
    regulator->output      = 0.0f;
    regulator->_prev_err[0] = 0.0f;
    regulator->_prev_err[1] = 0.0f;
}

float DSP_SimplePID_Update_f32(DSP_SimplePID_Instance_f32* regulator, const float err)
{
    // Update PID
    regulator->output = regulator->output + err * regulator->_a[0] + regulator->_prev_err[0] * regulator->_a[1]
                      + regulator->_prev_err[1] * regulator->_a[2];

    // Shift past samples
    regulator->_prev_err[1] = regulator->_prev_err[0];
    regulator->_prev_err[0] = err;

    return regulator->output;
}

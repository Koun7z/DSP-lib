/*
** ProcessControl.h
**
**  Created on: Jan 25, 2025
**      Author: Piotr Woliński
*/

#ifndef INC_PID_H_
#define INC_PID_H_

/**
 * @brief A simple, IIR based PID instance
 */
typedef struct
{
    // PID Config
    float _a[3];

    // PID State
    float _prev_err[2];
    float output;
} DSP_SimplePID_Instance_f32;

/**
 * @brief	    Initializes a simple, bare bone PID internal structure.
 *				The Kp, Ti and Td are parameters of the PID controller in the Standard Form.
 * @param[out] *regulator PID Instance to initialize
 * @param[in]   Kp		  Proportional gain
 * @param[in]   Ti		  Integration time constant
 * @param[in]   Td		  Differentiation time constant
 * @param[in]   Ts		  Fixed sample time
 */
void DSP_SimplePID_Init_f32(DSP_SimplePID_Instance_f32* regulator, float Kp, float Ti, float Td, float Ts);

/**
 * @brief		  Calculates PID response treating the regulator as a 2-nd order IIR filter
 * @param[inout] *regulator  Initialized PID instance
 * @param[in]     input      control error
 * @param[in]     dt         sampling period (time between two update calls)
 * @return 	      float      PID output
 */
float DSP_SimplePID_Update_f32(DSP_SimplePID_Instance_f32* regulator, float err);

/**
 * @brief  PID instance structure.
 *
 * @details Structure of a 'partial' 2D PID controller.
 *
 */
typedef struct
{
    // PID Parameters
    float K;           // Proportional gain
    float Ki;          // Integral gain
    float Kd[2];       // Differential gain
    float K_sp_ratio;  // Proportional SP ratio (default = 1)
    float D_sp_ratio;  // Differential SP ratio (default = 1)
    float out_max;      // Maximum output
    float out_min;      // Minimum output
    float int_rst_t;   // Integral windup reset time

    // PID State
    float _integral_state;  // Current integral value
    float _prev_diff;       // Previous differential output
    float _prev_pv;         // Previous process value
    float _prev_sp;         // Previous set point
} DSP_PID_Instance_f32;

/**
 * @brief	    Initializes internal PID structure.
 *				The Kp, Ti and Td are PID parameters in the Standard Form.
 *
 * @details     PID dynamics transform: G(s) = Kp * (1 + 1/(Ti*s) + Td*s/(1 + s/N))
 *
 * @param[out] *pid    PID Instance to initialize
 * @param[in]   Kp	   Proportional gain
 * @param[in]   Ti	   Integration time constant
 * @param[in]   Td	   Differentiation time constant
 * @param[in]	N	   D-term filter constant
 * @param[in]   Ts	   Fixed sampling time
 */
void DSP_PID_InitStd_f32(DSP_PID_Instance_f32* pid, float Kp, float Ti, float Td, float N, float Ts);

/**
 * @brief	    Initializes internal PID structure.
 *				The Kp, Ki and Kd are PID parameters in the Independent Parallel Form.
 *
 * @details     PID dynamics transform: G(s) = Kp + Ki/s + Kd*s/(1 + s/N)
 *
 * @param[out] *pid    PID Instance to initialize
 * @param[in]   Kp	   Proportional gain
 * @param[in]   Ki	   Integration gain
 * @param[in]   Kd	   Differentiation gain
 * @param[in]	N	   D-term filter constant
 * @param[in]   Ts	   Fixed sampling time
 */
void DSP_PID_InitParallel_f32(DSP_PID_Instance_f32* pid, float Kp, float Ki, float Kd, float N, float Ts);


/**
 * @brief		  Calculates PID response based on given input and updates internal regulator state
 * @param[inout] *pid      Initialized PID instance
 * @param[in]     sp       Process set point
 * @param[in]     pv       Value of controlled process output
 * @return 	      float    PID output
 */
float DSP_PID_Update_f32(DSP_PID_Instance_f32* pid, float sp, float pv);

/**
 * @brief	    Updates PID parameters without resetting the internal state.
 *				The Kp, Ti and Td are PID parameters in the Standard Form.
 * @param[out] *pid  Initialized PID instance
 * @param[in]   Kp    Proportional gain
 * @param[in]   Ti    Integration time constant
 * @param[in]   Td    Differentiation time constant
 * @param[in]	N     D-term filter constant
 * @param[in]   Ts    Fixed sampling time
 */
void DSP_PID_SetGainsStd_f32(DSP_PID_Instance_f32* pid, float Kp, float Ti, float Td, float N, float Ts);

/**
 * @brief	    Updates PID parameters without resetting the internal state.
 *				The Kp, Ti and Td are PID parameters in the Independent Parallel form.
 * @param[out] *pid  Initialized PID instance
 * @param[in]   Kp    Proportional gain
 * @param[in]   Ki    Integration gain
 * @param[in]   Kd    Differentiation gain
 * @param[in]	N     D-term filter constant
 * @param[in]   Ts    Fixed sampling time
 */
void DSP_PID_SetGainsParallel_f32(DSP_PID_Instance_f32* pid, float Kp, float Ki, float Kd, float N, float Ts);

/**
 * @brief       Sets the output and integral term saturation
 * @param[out] *pid  Initialized PID instance
 * @param[in]   min    Minimum PID output
 * @param[in]   max    Maximum PID output
 * @param[in]   Tt     Integral windup reset time constant
 * @param[in]   Ts     Fixed sampling time
 */
void DSP_PID_SetSaturation_f32(DSP_PID_Instance_f32* pid, float min, float max, float Tt, float Ts);

/**
 * @brief Sets how much of the set point is used in the proportional term.
 *
 * @details This feature allows to adjust the influence of the set point value on the proportional part of the PID controller.
 *          When the ratio is < 1.0, the K-term becomes:
 *          K(s) = Kp * ((ratio) * sp - pv)
 *          For ratio == 1.0, the pid behaves like the classic PID controller.
 *
 * @param pid      Initialized PID instance
 * @param ratio    Proportional set point ratio (0.0 to 1.0)
 */
void DSP_PID_SetProportionalRatio_f32(DSP_PID_Instance_f32* pid, float ratio);

/**
 * @brief Sets how much of the set point is used in the differential term.
 *
 * @details This feature allows to adjust the influence of the set point value on the differential part of the PID controller.
 *          This feature is intended to reduce or eliminate high output spikes on big set point changes.
 *          When the ratio is < 1.0, the D-term becomes:
 *          D(s) = Kd * ((ratio) * sp - pv) * s / (1 + s/N)
 *          For ratio == 1.0, the pid behaves like the classic PID controller.
 *
 * @param pid      Initialized PID instance
 * @param ratio    Differential set point ratio (0.0 to 1.0)
 */
void DSP_PID_SetDifferentialRatio_f32(DSP_PID_Instance_f32* pid, float ratio);

/**
 * @brief Reset the integral state
 *
 * @param pid  Initialized PID instance
 */
void DSP_PID_Reset_f32(DSP_PID_Instance_f32* pid);

/**
 * @brief  PID instance holding its parameters and internal state.
 */
typedef struct
{
    // PID Parameters
    double K;           // Proportional gain
    double Ki;          // Integral gain
    double Kd[2];       // Differential gain
    double K_sp_ratio;  // Proportional SP ratio (default = 1)
    double D_sp_ratio;  // Differential SP ratio (default = 1)
    double out_max;      // Maximum output
    double out_min;      // Minimum output
    double int_rst_t;   // Integral windup reset time

    // PID State
    double _integral_state;  // Current integral value
    double _prev_diff;       // Previous differential output
    double _prev_pv;         // Previous process value
    double _prev_sp;         // Previous set point
} DSP_PID_Instance_f64;

/**
 * @brief	    Initializes internal PID structure.
 *				The Kp, Ti and Td are PID parameters in the Standard Form.
 *
 * @details     PID dynamics transform: G(s) = Kp + 1/(Ti*s) + Td*s/(1 + s/N)
 *
 * @param[out] *pid    PID Instance to initialize
 * @param[in]   Kp	   Proportional gain
 * @param[in]   Ti	   Integration time constant
 * @param[in]   Td	   Differentiation time constant
 * @param[in]	N	   D-term filter constant
 * @param[in]   Ts	   Fixed sampling time
 */
void DSP_PID_InitStd_f64(DSP_PID_Instance_f64* pid, double Kp, double Ti, double Td, double N, double Ts);

/**
 * @brief	    Initializes internal PID structure.
 *				The Kp, Ki and Kd are PID parameters in the Parallel Form.
 *
 * @details     PID dynamics transform: G(s) = Kp + Ki/s + Kd*s/(1 + s/N)
 *
 * @param[out] *pid    PID Instance to initialize
 * @param[in]   Kp	   Proportional gain
 * @param[in]   Ki	   Integration gain
 * @param[in]   Kd	   Differentiation gain
 * @param[in]	N	   D-term filter constant
 * @param[in]   Ts	   Fixed sampling time
 */
void DSP_PID_InitParallel_f64(DSP_PID_Instance_f64* pid, double Kp, double Ki, double Kd, double N, double Ts);

/**
 * @brief		  Calculates PID response based on given input and updates internal regulator state
 * @param[inout] *pid       Initialized PID instance
 * @param[in]     sp        Process set point
 * @param[in]     pv        Value of controlled process output
 * @return 	      double    PID output
 */
double DSP_PID_Update_f64(DSP_PID_Instance_f64* pid, double sp, double pv);

/**
 * @brief	    Updates PID parameters without resetting the internal state.
 *				The Kp, Ti and Td are PID parameters in the Standard Form.
 * @param[out] *pid  Initialized PID instance
 * @param[in]   Kp    Proportional gain
 * @param[in]   Ti    Integration time constant
 * @param[in]   Td    Differentiation time constant
 * @param[in]	N     D-term filter constant
 * @param[in]   Ts    Fixed sampling time
 */
void DSP_PID_SetGainsStd_f64(DSP_PID_Instance_f64* pid, double Kp, double Ti, double Td, double N, double Ts);

/**
 * @brief	    Updates PID parameters without resetting the internal state.
 *				The Kp, Ti and Td are PID parameters in the Independent Parallel form.
 * @param[out] *pid  Initialized PID instance
 * @param[in]   Kp    Proportional gain
 * @param[in]   Ki    Integration gain
 * @param[in]   Kd    Differentiation gain
 * @param[in]	N     D-term filter constant
 * @param[in]   Ts    Fixed sampling time
 */
void DSP_PID_SetGainsParallel_f64(DSP_PID_Instance_f64* pid, double Kp, double Ki, double Kd, double N, double Ts);

/**
 * @brief       Sets the output and integral term saturation
 * @param[out] *pid    Initialized PID instance
 * @param[in]   min    Minimum PID output
 * @param[in]   max    Maximum PID output
 * @param[in]   Tt	   Integral windup reset time constant (0.0f to disable anti-windup)
 * @param[in]   Ts	   Fixed sampling time
 */
void DSP_PID_SetSaturation_f64(DSP_PID_Instance_f64* pid, double min, double max, double Tt, double Ts);

/**
 * @brief Sets how much of the set point is used in the proportional term.
 *
 * @details This feature allows to adjust the influence of the set point value on the proportional part of the PID controller.
 *          When the ratio is < 1.0, the K-term becomes:
 *          K(s) = Kp * ((ratio) * sp - pv)
 *          For ratio == 1.0, the pid behaves like the classic PID controller.
 *
 * @param pid      Initialized PID instance
 * @param ratio    Proportional set point ratio (0.0 to 1.0)
 */
void DSP_PID_SetProportionalRatio_f64(DSP_PID_Instance_f64* pid, double ratio);

/**
 * @brief Sets how much of the set point is used in the differential term.
 *
 * @details This feature allows to adjust the influence of the set point value on the differential part of the PID controller.
 *          This feature is intended to reduce or eliminate high output spikes on big set point changes.
 *          When the ratio is < 1.0, the D-term becomes:
 *          D(s) = Kd * ((ratio) * sp - pv) * s / (1 + s/N)
 *          For ratio == 1.0, the pid behaves like the classic PID controller.
 *
 * @param pid      Initialized PID instance
 * @param ratio    Differential set point ratio (0.0 to 1.0)
 */
void DSP_PID_SetDifferentialRatio_f64(DSP_PID_Instance_f64* pid, double ratio);

/**
 * @brief Reset the integral state
 *
 * @param pid  Initialized PID instance
 */
void DSP_PID_Reset_f64(DSP_PID_Instance_f64* pid);

#endif /* INC_PID_H_ */

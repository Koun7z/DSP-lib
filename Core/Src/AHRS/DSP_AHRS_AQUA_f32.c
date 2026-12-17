//
// Created by pwoli on 18.03.2025.
//

#include "DSP_AHRS_AQUA.h"
#include "DSP_AHRS_Config.h"

#include "DSP_AHRS_Common.h"
#include "DSP_Vec3.h"

#include <math.h>
#include <float.h>

#include <stdio.h>

int DSP_AHRS_AQUA_InitIMU_f32(DSP_AHRS_AQUA_Instance_f32* filter, const float AccGain)
{
    filter->AccGain         = AccGain;
    filter->MagGain         = 0.0f;
    filter->SLERP_Threshold = 0.9f;
    filter->AccCutoffLow    = FLT_MAX;
    filter->AccCutoffHigh   = FLT_MAX;

    return 0;
}

int DSP_AHRS_AQUA_InitMARG_f32(DSP_AHRS_AQUA_Instance_f32* filter, const float AccGain, const float MagGain)
{
    filter->AccGain         = AccGain;
    filter->MagGain         = MagGain;
    filter->SLERP_Threshold = 0.9f;
    filter->AccCutoffLow    = FLT_MAX;
    filter->AccCutoffHigh   = FLT_MAX;

    return 0;
}

void DSP_AHRS_AQUA_SetAccGain_f32(DSP_AHRS_AQUA_Instance_f32* filter, float AccGain)
{
    filter->AccGain = AccGain;
}

void DSP_AHRS_AQUA_SetMagGain_f32(DSP_AHRS_AQUA_Instance_f32* filter, float MagGain)
{
    filter->MagGain = MagGain;
}

void DSP_AHRS_AQUA_SetSLERPThreshold_f32(DSP_AHRS_AQUA_Instance_f32* filter, float SLERP_Threshold)
{
    filter->SLERP_Threshold = SLERP_Threshold;
}

void DSP_AHRS_AQUA_SetAccCutoff_f32(DSP_AHRS_AQUA_Instance_f32* filter, float AccCutoffLow, float AccCutoffHigh)
{
    if((AccCutoffLow < 0 || AccCutoffHigh < 0) || (AccCutoffLow > AccCutoffHigh)
       || (AccCutoffLow == 0.0f && AccCutoffHigh == 0.0f))
    {
        filter->AccCutoffLow  = FLT_MAX;
        filter->AccCutoffHigh = FLT_MAX;
        return;
    }

    filter->AccCutoffLow  = AccCutoffLow;
    filter->AccCutoffHigh = AccCutoffHigh;
}

void DSP_AHRS_AQUA_UpdateIMU_f32(const DSP_AHRS_AQUA_Instance_f32* filter,
                                 DSP_AHRS_DataInstance_f32* data,
                                 const float dt)
{
    float acc_data[3] = {
        data->AccData[0] - data->AccBias[0],
        data->AccData[1] - data->AccBias[1],
        data->AccData[2] - data->AccBias[2],
    };
    const float acc_norm = DSP_Vec3_Normalize_f32(acc_data);
    const float a_i      = acc_data[0];
    const float a_j      = acc_data[1];
    const float a_k      = acc_data[2];

    // Integrating local angular velocity
    const DSP_Quaternion_f32 omega_l = {
        .r = 0.0f,
        .i = data->GyroData[0] - data->GyroBias[0],
        .j = data->GyroData[1] - data->GyroBias[1],
        .k = data->GyroData[2] - data->GyroBias[2],
    };

    DSP_Quaternion_f32 delta_q_gyro;
    DSP_QT_Multiply_f32(&delta_q_gyro, &data->AttitudeEstimate, &omega_l);
    DSP_QT_Scale_f32(&delta_q_gyro, &delta_q_gyro, 0.5f * dt);

    DSP_Quaternion_f32 q_gyro;

    DSP_QT_Add_f32(&q_gyro, &data->AttitudeEstimate, &delta_q_gyro);
    DSP_QT_Normalize_f32(&q_gyro);

    // Calculating predicted gravity vector
    float g_pred[3] = {a_i, a_j, a_k};
    DSP_QT_RotateVector_f32(g_pred, &q_gyro);

    // Calculating accelerometer correction
    DSP_Quaternion_f32 delta_q_acc;
    if(g_pred[2] >= 0.0f)
    {
        const float sq_gk = sqrtf(2.0f * (g_pred[2] + 1.0f));

        delta_q_acc.r = sqrtf((g_pred[2] + 1.0f) / 2.0f);
        delta_q_acc.i = g_pred[1] / sq_gk;
        delta_q_acc.j = -g_pred[0] / sq_gk;
        delta_q_acc.k = 0.0f;
    }
    else
    {
        const float sq_gk = sqrtf(2.0f * (1.0f - g_pred[2]));

        delta_q_acc.r = -g_pred[1] / sq_gk;
        delta_q_acc.i = -sqrtf((1.0f - g_pred[2]) / 2.0f);
        delta_q_acc.j = 0.0f;
        delta_q_acc.k = -g_pred[0] / sq_gk;
    }

    // Simple adaptive gain
    float acc_gain = filter->AccGain * dt
                   * DSP_AHRS_GainFactor_f32(acc_norm, filter->AccCutoffLow, filter->AccCutoffHigh);

    const float acc_err = fabsf(acc_norm - 1.0f);
    if(acc_err > filter->AccCutoffHigh)
    {
        acc_gain = 0.0f;
    }
    else if(acc_err > filter->AccCutoffLow)
    {
        acc_gain *= (filter->AccCutoffHigh - acc_err) / (filter->AccCutoffHigh - filter->AccCutoffLow);
    }

    // Applying gain to accelerometer correction

#if !DSP_AHRS_AQUA_ENABLE_SLERP_BRANCH
    DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, acc_gain);
    delta_q_acc.r += 1.0f - acc_gain;
#else
    if(delta_q_acc.r > filter->SLERP_Threshold)
    {
        DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, acc_gain);
        delta_q_acc.r += 1.0f - acc_gain;
    }
    else
    {
        const float omega_slerp = acosf(delta_q_acc.r);
        const float sin_om      = sinf(omega_slerp);

        const float scale = sinf(acc_gain * omega_slerp) / sin_om;
        DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, scale);

        delta_q_acc.r += sinf((1.0f - acc_gain) * omega_slerp) / sin_om;
    }
#endif

    // Applying accelerometer correction
    DSP_QT_Multiply_f32(&data->AttitudeEstimate, &delta_q_acc, &q_gyro);
    DSP_QT_Normalize_f32(&data->AttitudeEstimate);
}


void DSP_AHRS_AQUA_UpdateMARG_f32(const DSP_AHRS_AQUA_Instance_f32* filter,
                                  DSP_AHRS_DataInstance_f32* data,
                                  const float dt)
{
    float acc_data[3] = {
        data->AccData[0] - data->AccBias[0],
        data->AccData[1] - data->AccBias[1],
        data->AccData[2] - data->AccBias[2],
    };
    const float acc_norm = DSP_Vec3_Normalize_f32(acc_data);
    const float a_i      = acc_data[0];
    const float a_j      = acc_data[1];
    const float a_k      = acc_data[2];

    // Integrating local angular velocity
    const DSP_Quaternion_f32 omega_l = {
        .r = 0.0f,
        .i = data->GyroData[0] - data->GyroBias[0],
        .j = data->GyroData[1] - data->GyroBias[1],
        .k = data->GyroData[2] - data->GyroBias[2],
    };

    DSP_Quaternion_f32 delta_q_gyro;
    DSP_QT_Multiply_f32(&delta_q_gyro, &data->AttitudeEstimate, &omega_l);
    DSP_QT_Scale_f32(&delta_q_gyro, &delta_q_gyro, 0.5f * dt);

    DSP_Quaternion_f32 q_gyro;

    DSP_QT_Add_f32(&q_gyro, &data->AttitudeEstimate, &delta_q_gyro);
    DSP_QT_Normalize_f32(&q_gyro);

    // Calculating predicted gravity vector
    float g_pred[3] = {a_i, a_j, a_k};
    DSP_QT_RotateVector_f32(g_pred, &q_gyro);

    // Calculating accelerometer correction
    DSP_Quaternion_f32 delta_q_acc;
    if(g_pred[2] >= 0.0f)
    {
        const float sq_gk = sqrtf(2.0f * (g_pred[2] + 1.0f));

        delta_q_acc.r = sqrtf((g_pred[2] + 1.0f) / 2.0f);
        delta_q_acc.i = g_pred[1] / sq_gk;
        delta_q_acc.j = -g_pred[0] / sq_gk;
        delta_q_acc.k = 0.0f;
    }
    else
    {
        const float sq_gk = sqrtf(2.0f * (1.0f - g_pred[2]));

        delta_q_acc.r = -g_pred[1] / sq_gk;
        delta_q_acc.i = -sqrtf((1.0f - g_pred[2]) / 2.0f);
        delta_q_acc.j = 0.0f;
        delta_q_acc.k = -g_pred[0] / sq_gk;
    }

    // Simple adaptive gain
    float acc_gain = filter->AccGain * dt
                   * DSP_AHRS_GainFactor_f32(acc_norm, filter->AccCutoffLow, filter->AccCutoffHigh);

    // Applying gain to accelerometer correction
#if !DSP_AHRS_AQUA_ENABLE_SLERP_BRANCH
    DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, acc_gain);
    delta_q_acc.r += 1.0f - acc_gain;
#else
    if(delta_q_acc.r > filter->SLERP_Threshold)
    {
        DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, acc_gain);
        delta_q_acc.r += 1.0f - acc_gain;
    }
    else
    {
        const float omega_slerp = acosf(delta_q_acc.r);
        const float sin_om      = sinf(omega_slerp);

        const float scale = sinf(acc_gain * omega_slerp) / sin_om;
        DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, scale);

        delta_q_acc.r += sinf((1.0f - acc_gain) * omega_slerp) / sin_om;
    }
#endif

    // Applying accelerometer correction
    DSP_QT_Multiply_f32(&data->AttitudeEstimate, &delta_q_acc, &q_gyro);
    DSP_QT_Normalize_f32(&data->AttitudeEstimate);

    /*
    ** Magnetometer yaw correction
    */

    if(filter->MagGain == 0.0f)
    {
        return;
    }

    float l[3] = {
        data->MagData[0] - data->MagBias[0],
        data->MagData[1] - data->MagBias[1],
        data->MagData[2] - data->MagBias[2],
    };
    DSP_QT_RotateVector_f32(l, &data->AttitudeEstimate);

    DSP_Quaternion_f32 delta_q_mag;
    const float gamma    = sqrtf(l[0] * l[0] + l[1] * l[1]);
    const float sq_gamma = sqrtf(gamma);

    if(l[0] >= 0)
    {
        delta_q_mag.r = sqrtf(gamma + l[0] * sq_gamma) / (sqrtf(2.0f) * sq_gamma);
        delta_q_mag.i = 0.0f;
        delta_q_mag.j = 0.0f;
        delta_q_mag.k = -l[1] / sqrtf(2.0f * (gamma + l[0] * sq_gamma));
    }
    else
    {
        delta_q_mag.r = l[1] / sqrtf(2.0f * (gamma - l[0] * sq_gamma));
        delta_q_mag.i = 0.0f;
        delta_q_mag.j = 0.0f;
        delta_q_mag.k = -sqrtf(gamma - l[0] * sq_gamma) / (sqrtf(2.0f) * sq_gamma);
    }
    const float mag_gain = filter->MagGain * dt;

#if !DSP_AHRS_AQUA_ENABLE_SLERP_BRANCH
    DSP_QT_Scale_f32(&delta_q_mag, &delta_q_mag, mag_gain);
    delta_q_mag.r += 1.0f - mag_gain;
#else
    if(DSP_AHRS_AQUA_ENABLE_SLERP_BRANCH == 0 || delta_q_mag.r > filter->SLERP_Threshold)
    {
        DSP_QT_Scale_f32(&delta_q_mag, &delta_q_mag, mag_gain);
        delta_q_mag.r += 1.0f - mag_gain;
    }
    else
    {
        const float omega_slerp = acosf(delta_q_mag.r);
        const float sin_om      = sinf(omega_slerp);

        const float scale = sinf(mag_gain * omega_slerp) / sin_om;
        DSP_QT_Scale_f32(&delta_q_mag, &delta_q_mag, scale);

        delta_q_mag.r += sinf((1.0f - mag_gain) * omega_slerp) / sin_om;
    }
#endif

    // Applying magnetometer correction
    DSP_QT_Multiply_f32(&data->AttitudeEstimate, &delta_q_mag, &data->AttitudeEstimate);
    DSP_QT_Normalize_f32(&data->AttitudeEstimate);
}

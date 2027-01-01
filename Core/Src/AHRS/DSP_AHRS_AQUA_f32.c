//
// Created by pwoli on 18.03.2025.
//

#include "DSP_AHRS_AQUA.h"
#include "DSP_AHRS_Config.h"

#include "DSP_AHRS_Common.h"
#include "DSP_Assert.h"
#include "DSP_Vec3.h"

#include <math.h>
#include <float.h>

int DSP_AHRS_AQUA_InitIMU_f32(DSP_AHRS_AQUA_Instance_f32* filter, const float AccGain)
{
    filter->acc_gain         = AccGain;
    filter->mag_gain         = 0.0f;
    filter->SLERP_threshold = 0.9f;
    filter->acc_cutoff_low    = FLT_MAX;
    filter->acc_cutoff_high   = FLT_MAX;

    return 0;
}

int DSP_AHRS_AQUA_InitMARG_f32(DSP_AHRS_AQUA_Instance_f32* filter, const float AccGain, const float MagGain)
{
    filter->acc_gain         = AccGain;
    filter->mag_gain         = MagGain;
    filter->SLERP_threshold = 0.9f;
    filter->acc_cutoff_low    = FLT_MAX;
    filter->acc_cutoff_high   = FLT_MAX;

    return 0;
}

void DSP_AHRS_AQUA_SetAccGain_f32(DSP_AHRS_AQUA_Instance_f32* filter, float AccGain)
{
    filter->acc_gain = AccGain;
}

void DSP_AHRS_AQUA_SetMagGain_f32(DSP_AHRS_AQUA_Instance_f32* filter, float MagGain)
{
    filter->mag_gain = MagGain;
}

void DSP_AHRS_AQUA_SetSLERPThreshold_f32(DSP_AHRS_AQUA_Instance_f32* filter, float SLERP_Threshold)
{
    filter->SLERP_threshold = SLERP_Threshold;
}

void DSP_AHRS_AQUA_SetAccCutoff_f32(DSP_AHRS_AQUA_Instance_f32* filter, float AccCutoffLow, float AccCutoffHigh)
{
    if((AccCutoffLow < 0 || AccCutoffHigh < 0) || (AccCutoffLow > AccCutoffHigh)
       || (AccCutoffLow == 0.0f && AccCutoffHigh == 0.0f))
    {
        filter->acc_cutoff_low  = FLT_MAX;
        filter->acc_cutoff_high = FLT_MAX;
        return;
    }

    filter->acc_cutoff_low  = AccCutoffLow;
    filter->acc_cutoff_high = AccCutoffHigh;
}

void DSP_AHRS_AQUA_UpdateIMU_f32(const DSP_AHRS_AQUA_Instance_f32* filter,
                                 DSP_AHRS_DataInstance_f32* data,
                                 const float dt)
{
    DSP_ASSERT(filter && data);
    DSP_ASSERT(dt > 0.0f);

    float acc_data[3] = {
        data->acc_data[0] - data->acc_bias[0],
        data->acc_data[1] - data->acc_bias[1],
        data->acc_data[2] - data->acc_bias[2],
    };
    const float acc_norm = DSP_Vec3_Normalize_f32(acc_data);
    const float a_i      = acc_data[0];
    const float a_j      = acc_data[1];
    const float a_k      = acc_data[2];

    // Integrating local angular velocity
    const DSP_Quaternion_f32 omega_l = {
        .r = 0.0f,
        .i = data->gyro_data[0] - data->gyro_bias[0],
        .j = data->gyro_data[1] - data->gyro_bias[1],
        .k = data->gyro_data[2] - data->gyro_bias[2],
    };

    DSP_Quaternion_f32 delta_q_gyro;
    DSP_QT_Multiply_f32(&delta_q_gyro, &data->attitude_estimate, &omega_l);
    DSP_QT_Scale_f32(&delta_q_gyro, &delta_q_gyro, 0.5f * dt);

    DSP_Quaternion_f32 q_gyro;

    DSP_QT_Add_f32(&q_gyro, &data->attitude_estimate, &delta_q_gyro);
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

        delta_q_acc.r = g_pred[1] / sq_gk;
        delta_q_acc.i = sqrtf((1.0f - g_pred[2]) / 2.0f);
        delta_q_acc.j = 0.0f;
        delta_q_acc.k = g_pred[0] / sq_gk;
    }

    if(delta_q_acc.r < 0.0f)
    {
        DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, -1.0f);
    }

    // Simple adaptive gain
    float acc_gain = filter->acc_gain * dt
                   * DSP_AHRS_GainFactor_f32(acc_norm, filter->acc_cutoff_low, filter->acc_cutoff_high);

    // Applying gain to accelerometer correction
#if !DSP_AHRS_AQUA_ENABLE_SLERP_BRANCH
    DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, acc_gain);
    delta_q_acc.r += 1.0f - acc_gain;
#else
    if(delta_q_acc.r > filter->SLERP_threshold)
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
    DSP_QT_Multiply_f32(&data->attitude_estimate, &delta_q_acc, &q_gyro);
    DSP_QT_Normalize_f32(&data->attitude_estimate);
}


void DSP_AHRS_AQUA_UpdateMARG_f32(const DSP_AHRS_AQUA_Instance_f32* filter,
                                  DSP_AHRS_DataInstance_f32* data,
                                  const float dt)
{
    DSP_ASSERT(filter && data);
    DSP_ASSERT(dt > 0.0f);

    float acc_data[3] = {
        data->acc_data[0] - data->acc_bias[0],
        data->acc_data[1] - data->acc_bias[1],
        data->acc_data[2] - data->acc_bias[2],
    };
    const float acc_norm = DSP_Vec3_Normalize_f32(acc_data);
    const float a_i      = acc_data[0];
    const float a_j      = acc_data[1];
    const float a_k      = acc_data[2];

    // Integrating local angular velocity
    const DSP_Quaternion_f32 omega_l = {
        .r = 0.0f,
        .i = data->gyro_data[0] - data->gyro_bias[0],
        .j = data->gyro_data[1] - data->gyro_bias[1],
        .k = data->gyro_data[2] - data->gyro_bias[2],
    };

    DSP_Quaternion_f32 delta_q_gyro;
    DSP_QT_Multiply_f32(&delta_q_gyro, &data->attitude_estimate, &omega_l);
    DSP_QT_Scale_f32(&delta_q_gyro, &delta_q_gyro, 0.5f * dt);

    DSP_Quaternion_f32 q_gyro;

    DSP_QT_Add_f32(&q_gyro, &data->attitude_estimate, &delta_q_gyro);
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

        delta_q_acc.r = g_pred[1] / sq_gk;
        delta_q_acc.i = sqrtf((1.0f - g_pred[2]) / 2.0f);
        delta_q_acc.j = 0.0f;
        delta_q_acc.k = g_pred[0] / sq_gk;
    }

    if(delta_q_acc.r < 0.0f)
    {
        DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, -1.0f);
    }


    // Simple adaptive gain
    float acc_gain = filter->acc_gain * dt
                   * DSP_AHRS_GainFactor_f32(acc_norm, filter->acc_cutoff_low, filter->acc_cutoff_high);

    // Applying gain to accelerometer correction
#if !DSP_AHRS_AQUA_ENABLE_SLERP_BRANCH
    DSP_QT_Scale_f32(&delta_q_acc, &delta_q_acc, acc_gain);
    delta_q_acc.r += 1.0f - acc_gain;
#else
    if(delta_q_acc.r > filter->SLERP_threshold)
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
    DSP_QT_Multiply_f32(&data->attitude_estimate, &delta_q_acc, &q_gyro);
    DSP_QT_Normalize_f32(&data->attitude_estimate);

    /*
    ** Magnetometer yaw correction
    */

    if(filter->mag_gain == 0.0f)
    {
        return;
    }

    float l[3] = {
        data->mag_data[0] - data->mag_bias[0],
        data->mag_data[1] - data->mag_bias[1],
        data->mag_data[2] - data->mag_bias[2],
    };
    DSP_QT_RotateVector_f32(l, &data->attitude_estimate);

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

    if(delta_q_mag.r < 0.0f)
    {
        DSP_QT_Scale_f32(&delta_q_mag, &delta_q_mag, -1.0f);
    }

    const float mag_gain = filter->mag_gain * dt;

#if !DSP_AHRS_AQUA_ENABLE_SLERP_BRANCH
    DSP_QT_Scale_f32(&delta_q_mag, &delta_q_mag, mag_gain);
    delta_q_mag.r += 1.0f - mag_gain;
#else
    if(delta_q_mag.r > filter->SLERP_threshold)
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
    DSP_QT_Multiply_f32(&data->attitude_estimate, &delta_q_mag, &data->attitude_estimate);
    DSP_QT_Normalize_f32(&data->attitude_estimate);
}

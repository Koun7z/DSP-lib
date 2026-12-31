#include "DSP_AHRS_Mahony.h"

#include "DSP_AHRS_Common.h"
#include "DSP_Vec3.h"
#include "DSP_Assert.h"

#include <float.h>

int DSP_AHRS_Mahony_Init_f32(DSP_AHRS_Mahony_Instance_f32* filter, float kp, float ki)
{
    filter->k_p = kp;
    filter->k_I = ki;

    filter->acc_cutoff_low  = FLT_MAX;
    filter->acc_cutoff_high = FLT_MAX;

    /* 0.5 by default, ignored for UpdateIMU */
    DSP_AHRS_Mahony_SetMagAccRatio_f32(filter, 0.5f);

    return 0;
}

void DSP_AHRS_Mahony_SetGain_f32(DSP_AHRS_Mahony_Instance_f32* filter, float kp, float ki)
{
    filter->k_p = kp;
    filter->k_I = ki;
}

void DSP_AHRS_Mahony_SetAccCutoff_f32(DSP_AHRS_Mahony_Instance_f32* filter, float cutoffLow, float cutoffHigh)
{
    filter->acc_cutoff_low  = cutoffLow;
    filter->acc_cutoff_high = cutoffHigh;
}

void DSP_AHRS_Mahony_SetMagAccRatio_f32(DSP_AHRS_Mahony_Instance_f32* filter, float magAccRatio)
{
    if(magAccRatio < 1e-6)
    {
        filter->_k_a = 1.0f;
        filter->_k_m = 0.0f;
    }
    else if(magAccRatio >= 1)
    {
        filter->_k_a = 0.0f;
        filter->_k_m = 1.0f;
    }
    else
    {
        filter->_k_a = 1.0f - magAccRatio;
        filter->_k_m = magAccRatio;
    }
}

void DSP_AHRS_Mahony_UpdateIMU_f32(DSP_AHRS_Mahony_Instance_f32* filter, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_ASSERT(filter && data);
    DSP_ASSERT(dt > 0.0f);

    const float p = data->gyro_data[0];
    const float q = data->gyro_data[1];
    const float r = data->gyro_data[2];


    float acc_data[3] = {
        data->acc_data[0] - data->acc_bias[0],
        data->acc_data[1] - data->acc_bias[1],
        data->acc_data[2] - data->acc_bias[2],
    };
    const float acc_norm = DSP_Vec3_Normalize_f32(acc_data);
    const float a_i      = acc_data[0];
    const float a_j      = acc_data[1];
    const float a_k      = acc_data[2];

    float g_pred[3] = {0.0f, 0.0f, 1.0f};
    DSP_QT_RotateVectorInv_f32(g_pred, &data->attitude_estimate);

    const float gain_mult = DSP_AHRS_GainFactor_f32(acc_norm, filter->acc_cutoff_low, filter->acc_cutoff_high);
    const float kp_acc    = gain_mult * filter->k_p;
    const float ki_acc    = gain_mult * filter->k_I;

    /* Cross product between measured and predicted gravity vector */
    float omega_m[3];
    omega_m[0] = (a_j * g_pred[2] - a_k * g_pred[1]);
    omega_m[1] = (a_k * g_pred[0] - a_i * g_pred[2]);
    omega_m[2] = (a_i * g_pred[1] - a_j * g_pred[0]);

    DSP_Quaternion_f32 omega = {
        .r = 0.0f,
        .i = p + kp_acc * omega_m[0] - data->gyro_bias[0],
        .j = q + kp_acc * omega_m[1] - data->gyro_bias[1],
        .k = r + kp_acc * omega_m[2] - data->gyro_bias[2],
    };

    // q_{k + 1} = q{k} + 0.5*q{k}*omega*dt
    DSP_Quaternion_f32 delta_q;
    DSP_QT_Multiply_f32(&delta_q, &data->attitude_estimate, &omega);
    DSP_QT_Scale_f32(&delta_q, &delta_q, 0.5f * dt);

    DSP_QT_Add_f32(&data->attitude_estimate, &data->attitude_estimate, &delta_q);
    DSP_QT_Normalize_f32(&data->attitude_estimate);

    data->gyro_bias[0] -= ki_acc * omega_m[0] * dt;
    data->gyro_bias[1] -= ki_acc * omega_m[1] * dt;
    data->gyro_bias[2] -= ki_acc * omega_m[2] * dt;
}

void DSP_AHRS_Mahony_UpdateMARG_f32(DSP_AHRS_Mahony_Instance_f32* filter, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_ASSERT(filter && data);
    DSP_ASSERT(dt > 0.0f);

    const float p = data->gyro_data[0];
    const float q = data->gyro_data[1];
    const float r = data->gyro_data[2];

    float mag_data[3] = {
        data->mag_data[0] - data->mag_bias[0],
        data->mag_data[1] - data->mag_bias[1],
        data->mag_data[2] - data->mag_bias[2],
    };
    DSP_Vec3_Normalize_f32(mag_data);
    const float b_i = mag_data[0];
    const float b_j = mag_data[1];
    const float b_k = mag_data[2];

    float b_pred[3] = {data->mag_ref[0], data->mag_ref[1], data->mag_ref[2]};
    DSP_QT_RotateVectorInv_f32(b_pred, &data->attitude_estimate);

    // Cross product between measured and predicted magnetic vector
    float omega_m[3];
    omega_m[0] = filter->_k_m * (b_j * b_pred[2] - b_k * b_pred[1]);
    omega_m[1] = filter->_k_m * (b_k * b_pred[0] - b_i * b_pred[2]);
    omega_m[2] = filter->_k_m * (b_i * b_pred[1] - b_j * b_pred[0]);

    if(filter->_k_a != 0.0f)
    {
        float acc_data[3] = {
            data->acc_data[0] - data->acc_bias[0],
            data->acc_data[1] - data->acc_bias[1],
            data->acc_data[2] - data->acc_bias[2],
        };
        const float acc_norm = DSP_Vec3_Normalize_f32(acc_data);
        const float a_i      = acc_data[0];
        const float a_j      = acc_data[1];
        const float a_k      = acc_data[2];

        const float kp_acc = filter->_k_a
                           * DSP_AHRS_GainFactor_f32(acc_norm, filter->acc_cutoff_low, filter->acc_cutoff_high);

        float g_pred[3] = {0.0f, 0.0f, 1.0f};
        DSP_QT_RotateVectorInv_f32(g_pred, &data->attitude_estimate);

        // Cross product between measured and predicted gravity vector
        omega_m[0] += kp_acc * (a_j * g_pred[2] - a_k * g_pred[1]);
        omega_m[1] += kp_acc * (a_k * g_pred[0] - a_i * g_pred[2]);
        omega_m[2] += kp_acc * (a_i * g_pred[1] - a_j * g_pred[0]);
    }

    DSP_Quaternion_f32 omega = {
        .r = 0.0f,
        .i = p + filter->k_p * omega_m[0] - data->gyro_bias[0],
        .j = q + filter->k_p * omega_m[1] - data->gyro_bias[1],
        .k = r + filter->k_p * omega_m[2] - data->gyro_bias[2],
    };

    // q_{k + 1} = q{k} + 0.5*q{k}*omega*dt
    DSP_Quaternion_f32 delta_q;
    DSP_QT_Multiply_f32(&delta_q, &data->attitude_estimate, &omega);
    DSP_QT_Scale_f32(&delta_q, &delta_q, 0.5f * dt);

    DSP_QT_Add_f32(&data->attitude_estimate, &data->attitude_estimate, &delta_q);
    DSP_QT_Normalize_f32(&data->attitude_estimate);

    data->gyro_bias[0] -= filter->k_I * omega_m[0] * dt;
    data->gyro_bias[1] -= filter->k_I * omega_m[1] * dt;
    data->gyro_bias[2] -= filter->k_I * omega_m[2] * dt;
}
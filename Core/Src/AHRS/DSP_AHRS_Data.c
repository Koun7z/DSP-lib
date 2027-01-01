#include "DSP_AHRS_Data.h"

#include "DSP_IIR.h"
#include "DSP_Assert.h"
#include "DSP_Vec3.h"

void DSP_AHRS_DataInit_f32(DSP_AHRS_DataInstance_f32* data)
{
    data->gyro_data[0] = 0.0f;
    data->gyro_data[1] = 0.0f;
    data->gyro_data[2] = 0.0f;

    data->gyro_bias[0] = 0.0f;
    data->gyro_bias[1] = 0.0f;
    data->gyro_bias[2] = 0.0f;

    data->acc_data[0] = 0.0f;
    data->acc_data[1] = 0.0f;
    data->acc_data[2] = 1.0f;

    data->acc_bias[0] = 0.0f;
    data->acc_bias[1] = 0.0f;
    data->acc_bias[2] = 0.0f;

    data->mag_data[0] = 1.0f;
    data->mag_data[1] = 0.0f;
    data->mag_data[2] = 0.0f;

    data->mag_bias[0] = 0.0f;
    data->mag_bias[1] = 0.0f;
    data->mag_bias[2] = 0.0f;

    data->mag_ref[0] = 1.0f;
    data->mag_ref[1] = 0.0f;
    data->mag_ref[2] = 0.0f;

    data->attitude_estimate = (DSP_Quaternion_f32) {
        {1, 0, 0, 0},
    };  // Identity quaternion

    data->_gyro_filters = NULL;
    data->_acc_filters  = NULL;
    data->_mag_filters  = NULL;
}

void DSP_AHRS_InitAttitude_IMU_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3])
{
    DSP_ASSERT(data && accData);

    float a[3] = {accData[0], accData[1], accData[2]};
    DSP_Vec3_Normalize_f32(a);
    const float a_i = a[0];
    const float a_j = a[1];
    const float a_k = a[2];

    const float m_i = 1.0f;
    const float m_j = 0.0f;
    const float m_k = 0.0f;

    const float m_N = sqrtf(m_i * m_i + m_j * m_j);
    const float m_D = m_k;


    data->attitude_estimate.r = -a_j * (m_N + m_i) + a_i * m_j;
    data->attitude_estimate.i = (a_k - 1.0f) * (m_N + m_i) + a_i * (m_D - m_k);
    data->attitude_estimate.j = m_j * (a_k - 1.0f) + a_j * (m_D - m_k);
    data->attitude_estimate.k = a_k * m_D - a_i * m_N - m_k;
    DSP_QT_Normalize_f32(&data->attitude_estimate);
}

void DSP_AHRS_InitAttitude_MARG_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3], const float magData[3])
{
    DSP_ASSERT(data && accData && magData);

    float a[3] = {accData[0], accData[1], accData[2]};
    DSP_Vec3_Normalize_f32(a);
    const float a_i = a[0];
    const float a_j = a[1];
    const float a_k = a[2];


    float m[3] = {magData[0], magData[1], magData[2]};
    DSP_Vec3_Normalize_f32(m);
    const float m_i = m[0];
    const float m_j = m[1];
    const float m_k = m[2];

    const float m_N = sqrtf(m_i * m_i + m_j * m_j);
    const float m_D = m_k;


    data->attitude_estimate.r = -a_j * (m_N + m_i) + a_i * m_j;
    data->attitude_estimate.i = (a_k - 1.0f) * (m_N + m_i) + a_i * (m_D - m_k);
    data->attitude_estimate.j = m_j * (a_k - 1.0f) + a_j * (m_D - m_k);
    data->attitude_estimate.k = a_k * m_D - a_i * m_N - m_k;
    DSP_QT_Normalize_f32(&data->attitude_estimate);
}

void DSP_AHRS_SetMagneticReference_f32(DSP_AHRS_DataInstance_f32* data, const float magRef[3])
{
    DSP_ASSERT(data && magRef);

    data->mag_ref[0] = magRef[0];
    data->mag_ref[1] = magRef[1];
    data->mag_ref[2] = magRef[2];
}

void DSP_AHRS_SetGyroBias_f32(DSP_AHRS_DataInstance_f32* data, const float gyroBias[3])
{
    DSP_ASSERT(data && gyroBias);

    data->gyro_bias[0] = gyroBias[0];
    data->gyro_bias[1] = gyroBias[1];
    data->gyro_bias[2] = gyroBias[2];
}

void DSP_AHRS_SetAccBias_f32(DSP_AHRS_DataInstance_f32* data, const float accBias[3])
{
    DSP_ASSERT(data && accBias);

    data->acc_bias[0] = accBias[0];
    data->acc_bias[1] = accBias[1];
    data->acc_bias[2] = accBias[2];
}

void DSP_AHRS_SetMagBias_f32(DSP_AHRS_DataInstance_f32* data, const float magBias[3])
{
    DSP_ASSERT(data && magBias);

    data->mag_bias[0] = magBias[0];
    data->mag_bias[1] = magBias[1];
    data->mag_bias[2] = magBias[2];
}

void DSP_AHRS_AddGyroFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 gyroFilter[3])
{
    DSP_ASSERT(data && gyroFilter);

    data->_gyro_filters = gyroFilter;
}

void DSP_AHRS_AddAccFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 accFilter[3])
{
    DSP_ASSERT(data && accFilter);

    data->_acc_filters = accFilter;
}

void DSP_AHRS_AddMagFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 magFilter[3])
{
    DSP_ASSERT(data && magFilter);

    data->_mag_filters = magFilter;
}

void DSP_AHRS_UpdateFilterGyroData_f32(DSP_AHRS_DataInstance_f32* data, const float gyroData[3])
{
    DSP_ASSERT(data->_gyro_filters);

    for(size_t i = 0; i < 3; i++)
    {
        data->gyro_data[i] = DSP_IIR_RT_Update_f32(&data->_gyro_filters[i], gyroData[i]);
    }
}

void DSP_AHRS_UpdateFilterAccData_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3])
{
    DSP_ASSERT(data->_acc_filters);

    for(size_t i = 0; i < 3; i++)
    {
        data->acc_data[i] = DSP_IIR_RT_Update_f32(&data->_acc_filters[i], accData[i]);
    }
}

void DSP_AHRS_UpdateFilterMagData_f32(DSP_AHRS_DataInstance_f32* data, const float magData[3])
{
    DSP_ASSERT(data->_mag_filters);

    for(size_t i = 0; i < 3; i++)
    {
        data->mag_data[i] = DSP_IIR_RT_Update_f32(&data->_mag_filters[i], magData[i]);
    }
}
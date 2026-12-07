#include "DSP_AHRS_Data.h"
#include "DSP_IIR.h"
#include "DSP_Assert.h"
#include "DSP_Vec3.h"

void DSP_AHRS_DataInit_f32(DSP_AHRS_DataInstance_f32* data)
{
    data->GyroData[0] = 0.0f;
    data->GyroData[1] = 0.0f;
    data->GyroData[2] = 0.0f;

    data->GyroBias[0] = 0.0f;
    data->GyroBias[1] = 0.0f;
    data->GyroBias[2] = 0.0f;

    data->AccData[0] = 0.0f;
    data->AccData[1] = 0.0f;
    data->AccData[2] = 1.0f;

    data->AccBias[0] = 0.0f;
    data->AccBias[1] = 0.0f;
    data->AccBias[2] = 0.0f;

    data->MagData[0] = 1.0f;
    data->MagData[1] = 0.0f;
    data->MagData[2] = 0.0f;

    data->MagBias[0] = 0.0f;
    data->MagBias[1] = 0.0f;
    data->MagBias[2] = 0.0f;

    data->MagRef[0] = 1.0f;
    data->MagRef[1] = 0.0f;
    data->MagRef[2] = 0.0f;

    data->AttitudeEstimate = (DSP_Quaternion_f32) {
        {1, 0, 0, 0},
    };  // Identity quaternion

    data->_gyroFilters = NULL;
    data->_accFilters  = NULL;
    data->_magFilters  = NULL;
}

void DSP_AHRS_InitAttitude_IMU_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3])
{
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


    data->AttitudeEstimate.r = -a_j * (m_N + m_i) + a_i * m_j;
    data->AttitudeEstimate.i = (a_k - 1.0f) * (m_N + m_i) + a_i * (m_D - m_k);
    data->AttitudeEstimate.j = m_j * (a_k - 1.0f) + a_j * (m_D - m_k);
    data->AttitudeEstimate.k = a_k * m_D - a_i * m_N - m_k;
    DSP_QT_Normalize_f32(&data->AttitudeEstimate);
}

void DSP_AHRS_InitAttitude_MARG_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3], const float magData[3])
{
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


    data->AttitudeEstimate.r = -a_j * (m_N + m_i) + a_i * m_j;
    data->AttitudeEstimate.i = (a_k - 1.0f) * (m_N + m_i) + a_i * (m_D - m_k);
    data->AttitudeEstimate.j = m_j * (a_k - 1.0f) + a_j * (m_D - m_k);
    data->AttitudeEstimate.k = a_k * m_D - a_i * m_N - m_k;
    DSP_QT_Normalize_f32(&data->AttitudeEstimate);
}

void DSP_AHRS_SetMagneticReference_f32(DSP_AHRS_DataInstance_f32* data, const float magRef[3])
{
    data->MagRef[0] = magRef[0];
    data->MagRef[1] = magRef[1];
    data->MagRef[2] = magRef[2];
}

void DSP_AHRS_SetGyroBias_f32(DSP_AHRS_DataInstance_f32* data, const float gyroBias[3])
{
    data->GyroBias[0] = gyroBias[0];
    data->GyroBias[1] = gyroBias[1];
    data->GyroBias[2] = gyroBias[2];
}

void DSP_AHRS_SetAccBias_f32(DSP_AHRS_DataInstance_f32* data, const float accBias[3])
{
    data->AccBias[0] = accBias[0];
    data->AccBias[1] = accBias[1];
    data->AccBias[2] = accBias[2];
}

void DSP_AHRS_SetMagBias_f32(DSP_AHRS_DataInstance_f32* data, const float magBias[3])
{
    data->MagBias[0] = magBias[0];
    data->MagBias[1] = magBias[1];
    data->MagBias[2] = magBias[2];
}

void DSP_AHRS_AddGyroFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 gyroFilter[3])
{
    data->_gyroFilters = gyroFilter;
}

void DSP_AHRS_AddAccFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 accFilter[3])
{
    data->_accFilters = accFilter;
}

void DSP_AHRS_AddMagFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 magFilter[3])
{
    data->_magFilters = magFilter;
}

void DSP_AHRS_UpdateFilterGyroData_f32(DSP_AHRS_DataInstance_f32* data, const float gyroData[3])
{
    DSP_ASSERT(data->_gyroFilters);

    for(size_t i = 0; i < 3; i++)
    {
        data->GyroData[i] = DSP_IIR_RT_Update_f32(&data->_gyroFilters[i], gyroData[i]);
    }
}

void DSP_AHRS_UpdateFilterAccData_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3])
{
    DSP_ASSERT(data->_accFilters);

    for(size_t i = 0; i < 3; i++)
    {
        data->AccData[i] = DSP_IIR_RT_Update_f32(&data->_accFilters[i], accData[i]);
    }
}

void DSP_AHRS_UpdateFilterMagData_f32(DSP_AHRS_DataInstance_f32* data, const float magData[3])
{
    DSP_ASSERT(data->_magFilters);

    for(size_t i = 0; i < 3; i++)
    {
        data->MagData[i] = DSP_IIR_RT_Update_f32(&data->_magFilters[i], magData[i]);
    }
}
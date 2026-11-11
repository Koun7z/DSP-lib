#include "DSP_AHRS_Data.h"
#include "DSP_IIR.h"
#include "DSP_Assert.h"

void DSP_AHRS_DataInit_f32(DSP_AHRS_DataInstance_f32* instance)
{
    instance->GyroData[0] = 0.0f;
    instance->GyroData[1] = 0.0f;
    instance->GyroData[2] = 0.0f;

    instance->GyroBias[0] = 0.0f;
    instance->GyroBias[1] = 0.0f;
    instance->GyroBias[2] = 0.0f;

    instance->AccData[0] = 0.0f;
    instance->AccData[1] = 0.0f;
    instance->AccData[2] = 1.0f;

    instance->AccBias[0] = 0.0f;
    instance->AccBias[1] = 0.0f;
    instance->AccBias[2] = 0.0f;

    instance->MagData[0] = 1.0f;
    instance->MagData[1] = 0.0f;
    instance->MagData[2] = 0.0f;

    instance->MagBias[0] = 0.0f;
    instance->MagBias[1] = 0.0f;
    instance->MagBias[2] = 0.0f;

    instance->MagRef[0] = 1.0f;
    instance->MagRef[1] = 0.0f;
    instance->MagRef[2] = 0.0f;

    instance->AttitudeEstimate = (DSP_Quaternion_f32) {
        {1, 0, 0, 0},
    };  // Identity quaternion

    instance->_gyroFilters = NULL;
    instance->_accFilters  = NULL;
    instance->_magFilters  = NULL;
}

void DSP_AHRS_SetMagneticReference_f32(DSP_AHRS_DataInstance_f32* instance, const float magRef[3])
{
    instance->MagRef[0] = magRef[0];
    instance->MagRef[1] = magRef[1];
    instance->MagRef[2] = magRef[2];
}

void DSP_AHRS_SetGyroBias_f32(DSP_AHRS_DataInstance_f32* instance, const float gyroBias[3])
{
    instance->GyroBias[0] = gyroBias[0];
    instance->GyroBias[1] = gyroBias[1];
    instance->GyroBias[2] = gyroBias[2];
}

void DSP_AHRS_SetAccBias_f32(DSP_AHRS_DataInstance_f32* instance, const float accBias[3])
{
    instance->AccBias[0] = accBias[0];
    instance->AccBias[1] = accBias[1];
    instance->AccBias[2] = accBias[2];
}

void DSP_AHRS_SetMagBias_f32(DSP_AHRS_DataInstance_f32* instance, const float magBias[3])
{
    instance->MagBias[0] = magBias[0];
    instance->MagBias[1] = magBias[1];
    instance->MagBias[2] = magBias[2];
}

void DSP_AHRS_AddGyroFilters_f32(DSP_AHRS_DataInstance_f32* instance, DSP_IIR_RT_Instance_f32 gyroFilter[3])
{
    instance->_gyroFilters = gyroFilter;
}

void DSP_AHRS_AddAccFilters_f32(DSP_AHRS_DataInstance_f32* instance, DSP_IIR_RT_Instance_f32 accFilter[3])
{
    instance->_accFilters = accFilter;
}

void DSP_AHRS_AddMagFilters_f32(DSP_AHRS_DataInstance_f32* instance, DSP_IIR_RT_Instance_f32 magFilter[3])
{
    instance->_magFilters = magFilter;
}

void DSP_AHRS_UpdateFilterGyroData_f32(DSP_AHRS_DataInstance_f32* instance, const float gyroData[3])
{
    DSP_ASSERT(instance->_gyroFilters);

    for(size_t i = 0; i < 3; i++)
    {
        instance->GyroData[i] = DSP_IIR_RT_Update_f32(&instance->_gyroFilters[i], gyroData[i]);
    }
}

void DSP_AHRS_UpdateFilterAccData_f32(DSP_AHRS_DataInstance_f32* instance, const float accData[3])
{
    DSP_ASSERT(instance->_accFilters);

    for(size_t i = 0; i < 3; i++)
    {
        instance->AccData[i] = DSP_IIR_RT_Update_f32(&instance->_accFilters[i], accData[i]);
    }
}

void DSP_AHRS_UpdateFilterMagData_f32(DSP_AHRS_DataInstance_f32* instance, const float magData[3])
{
    DSP_ASSERT(instance->_magFilters);

    for(size_t i = 0; i < 3; i++)
    {
        instance->MagData[i] = DSP_IIR_RT_Update_f32(&instance->_magFilters[i], magData[i]);
    }
}
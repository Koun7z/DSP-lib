#ifndef DSP_ATTITUDE_COMMON_H
#define DSP_ATTITUDE_COMMON_H

#include "DSP_Quaternion.h"
#include "DSP_IIR.h"

typedef struct DSP_AHRS_DataInstance_f32
{
    DSP_Quaternion_f32 AttitudeEstimate;

    float GyroData[3];
    float GyroBias[3];
    DSP_IIR_RT_Instance_f32* _gyroFilters;

    float AccData[3];
    float AccBias[3];
    DSP_IIR_RT_Instance_f32* _accFilters;

    float MagData[3];
    float MagBias[3];
    float MagRef[3];
    DSP_IIR_RT_Instance_f32* _magFilters;
} DSP_AHRS_DataInstance_f32;

void DSP_AHRS_DataInit_f32(DSP_AHRS_DataInstance_f32* data);

void DSP_AHRS_InitAttitude_IMU_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3]);

void DSP_AHRS_InitAttitude_MARG_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3], const float magData[3]);

void DSP_AHRS_SetMagneticReference_f32(DSP_AHRS_DataInstance_f32* data, const float magRef[3]);

/**
 * @brief Add filter instances for gyroscope data prefiltering
 *
 * @param data   AHRS data data
 * @param gyroFilter Array of 3 separate and initialized IIR filter instances for X, Y, Z gyroscope data
 */
void DSP_AHRS_AddGyroFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 gyroFilter[3]);

/**
 * @brief Add filter instances for accelerometer data prefiltering
 *
 * @param data   AHRS data data
 * @param accFilter Array of 3 separate and initialized IIR filter instances for X, Y, Z accelerometer data
 */
void DSP_AHRS_AddAccFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 accFilter[3]);

/**
 * @brief Add filter instances for magnetometer data prefiltering
 *
 * @param data   AHRS data data
 * @param magFilter Array of 3 separate and initialized IIR filter instances for X, Y, Z magnetometer data
 */
void DSP_AHRS_AddMagFilters_f32(DSP_AHRS_DataInstance_f32* data, DSP_IIR_RT_Instance_f32 magFilter[3]);

static inline void DSP_AHRS_UpdateGyroData_f32(DSP_AHRS_DataInstance_f32* data, const float gyroData[3])
{
    data->GyroData[0] = gyroData[0];
    data->GyroData[1] = gyroData[1];
    data->GyroData[2] = gyroData[2];
}

static inline void DSP_AHRS_UpdateAccData_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3])
{
    data->AccData[0] = accData[0];
    data->AccData[1] = accData[1];
    data->AccData[2] = accData[2];
}

static inline void DSP_AHRS_UpdateMagData_f32(DSP_AHRS_DataInstance_f32* data, const float magData[3])
{
    data->MagData[0] = magData[0];
    data->MagData[1] = magData[1];
    data->MagData[2] = magData[2];
}

void DSP_AHRS_SetGyroBias_f32(DSP_AHRS_DataInstance_f32* data, const float gyroBias[3]);

void DSP_AHRS_SetAccBias_f32(DSP_AHRS_DataInstance_f32* data, const float accBias[3]);

void DSP_AHRS_SetMagBias_f32(DSP_AHRS_DataInstance_f32* data, const float magBias[3]);

void DSP_AHRS_UpdateFilterGyroData_f32(DSP_AHRS_DataInstance_f32* data, const float gyroData[3]);

void DSP_AHRS_UpdateFilterAccData_f32(DSP_AHRS_DataInstance_f32* data, const float accData[3]);

void DSP_AHRS_UpdateFilterMagData_f32(DSP_AHRS_DataInstance_f32* data, const float magData[3]);
#endif  // DSP_ATTITUDE_COMMON_H

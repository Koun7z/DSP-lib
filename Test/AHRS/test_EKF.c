#include "DSP_AHRS_EKF.h"

#include "test_registry.h"
#include "AHRS_TestUtils.h"

#include <stdio.h>
#include <stdlib.h>

#define BASE_BLOCK_SIZE 128

START_TEST(synth_data)
{
    const char* input_path  = "./python/data/ahrs_synth_data.csv";
    const char* output_path = "./python/data/ahrs_ekf_synth_output.csv";

    char* full_path     = get_full_path(input_path);
    char* full_out_path = get_full_path(output_path);

    size_t cnt                 = 0;
    AHRS_TestData_t* test_data = AHRS_LoadTestData(full_path, &cnt);
    if(test_data == NULL || cnt == 0)
    {
        ck_abort_msg("Failed to load test data");
    }

    DSP_AHRS_EKF_Instance_f32 ekf_filter;
    // clang-format off
    float gyro_noise[3 * 3] = {   // Process noise covariance
        0.01f, 0.0f, 0.0f,
        0.0f, 0.01f, 0.0f,
        0.0f, 0.0f, 0.01f,
    };

    float acc_noise[3 * 3] =  {   // Measurement noise covariance
        0.15f, 0.0f, 0.0f,
        0.0f, 0.15f, 0.0f,
        0.0f, 0.0f, 0.15f,
    };
    // clang-format on
    int status = DSP_AHRS_EKF_InitIMU_f32(&ekf_filter, gyro_noise, acc_noise);
    ck_assert_int_eq(status, 0);

    DSP_AHRS_DataInstance_f32 data;
    DSP_AHRS_DataInit_f32(&data);

    FILE* fw = fopen(full_out_path, "w");
    fprintf(fw, "# %s\n", full_path);

    bool passed = true;
    for(size_t i = 0; i < cnt; i++)
    {
        DSP_AHRS_UpdateGyroData_f32(&data, test_data[i].GyroData);
        DSP_AHRS_UpdateAccData_f32(&data, test_data[i].AccData);
        DSP_AHRS_UpdateMagData_f32(&data, test_data[i].MagData);


        DSP_AHRS_EKF_UpdateIMU_f32(&ekf_filter, &data, 0.01f);
        fprintf(fw, "%f,%f,%f,%f\n", data.attitude_estimate.r, data.attitude_estimate.i, data.attitude_estimate.j,
                data.attitude_estimate.k);

        // With no noise in data, the EKF should be able to track the reference almost perfectly.
        // Simple test if the filter at lest converges on the expected value.
        float diff = fabsf(data.attitude_estimate.r - test_data[i].AttitudeReference.r)
                   + fabsf(data.attitude_estimate.i - test_data[i].AttitudeReference.i)
                   + fabsf(data.attitude_estimate.j - test_data[i].AttitudeReference.j)
                   + fabsf(data.attitude_estimate.k - test_data[i].AttitudeReference.k);
        if(diff > 0.1f)
        {
            passed = false;
        }
    }

    free(test_data);
    fclose(fw);
    free(full_path);
    free(full_out_path);

    ck_assert_msg(passed, "EKF AHRS output saved to %s", full_out_path);
}

START_TEST(RepoIMU_data)
{
    const char* input_path  = "./Test/RepoIMU/TStick/TStick_Test02_Trial1.csv";
    const char* output_path = "./python/data/ahrs_ekf_RepoIMU_output.csv";

    char* full_path     = get_full_path(input_path);
    char* full_out_path = get_full_path(output_path);

    size_t cnt                 = 0;
    AHRS_TestData_t* test_data = AHRS_LoadTestData(full_path, &cnt);
    if(test_data == NULL || cnt == 0)
    {
        ck_abort_msg("Failed to load test data");
    }

    DSP_AHRS_EKF_Instance_f32 ekf_filter;
    // clang-format off
    float gyro_noise[3 * 3] = {   // Process noise covariance
        0.01f, 0.0f, 0.0f,
        0.0f, 0.01f, 0.0f,
        0.0f, 0.0f, 0.01f,
    };

    float acc_noise[3 * 3] =  {   // Measurement noise covariance
        0.15f, 0.0f, 0.0f,
        0.0f, 0.15f, 0.0f,
        0.0f, 0.0f, 0.15f,
    };
    // clang-format on
    int status = DSP_AHRS_EKF_InitIMU_f32(&ekf_filter, gyro_noise, acc_noise);
    ck_assert_int_eq(status, 0);

    DSP_AHRS_DataInstance_f32 data;
    DSP_AHRS_DataInit_f32(&data);

    FILE* fw = fopen(full_out_path, "w");
    fprintf(fw, "# %s\n", full_path);

    for(size_t i = 0; i < cnt; i++)
    {
        DSP_AHRS_UpdateGyroData_f32(&data, test_data[i].GyroData);
        DSP_AHRS_UpdateAccData_f32(&data, test_data[i].AccData);
        DSP_AHRS_UpdateMagData_f32(&data, test_data[i].MagData);

        DSP_AHRS_EKF_UpdateIMU_f32(&ekf_filter, &data, 0.01f);
        fprintf(fw, "%f,%f,%f,%f\n", data.attitude_estimate.r, data.attitude_estimate.i, data.attitude_estimate.j,
                data.attitude_estimate.k);
    }

    free(test_data);
    fclose(fw);
    free(full_path);
    free(full_out_path);

    ck_assert_msg(1, "EKF AHRS output saved to %s", full_out_path);
}


__attribute__((constructor)) void register_EKF_tests()
{
    tr_add_test("AHRS", "EKF", synth_data);
    tr_add_test("AHRS", "EKF", RepoIMU_data);
}
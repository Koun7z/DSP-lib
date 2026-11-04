#include "DSP_Benchmark.h"
#include "DSP_AHRS_EKF.h"

#include "AHRS/AHRS_TestUtils.h"

DSP_AHRS_EKF_Instance_f32 ekf_filter;


DSP_AHRS_DataInstance_f32 ekf_data;
AHRS_TestData_t* ekf_test_data = NULL;

// clang-format off
const float gyro_noise[3 * 3] = {
    0.01f, 0.0f, 0.0f,
    0.0f, 0.01f, 0.0f,
    0.0f, 0.0f, 0.01f,
};

const float acc_noise[3 * 3] =  {
    0.15f, 0.0f, 0.0f,
    0.0f, 0.15f, 0.0f,
    0.0f, 0.0f, 0.15f,
};
// clang-format on

static inline void ekf_bench_f(size_t cnt)
{
    DSP_AHRS_EKF_InitIMU_f32(&ekf_filter, gyro_noise, acc_noise);
    DSP_AHRS_DataInit_f32(&ekf_data);

    for(size_t i = 0; i < cnt; i++)
    {
        DSP_AHRS_UpdateGyroData_f32(&ekf_data, ekf_test_data->GyroData);
        DSP_AHRS_UpdateAccData_f32(&ekf_data, ekf_test_data->AccData);
        // DSP_AHRS_UpdateMagData_f32(&data, test_data->MagData);

        DSP_AHRS_EKF_UpdateIMU_f32(&ekf_filter, &ekf_data, 0.01f);
    }
}

static inline int test_ekf(size_t count)
{
    const size_t reps = 1000;

    const char* input_path = "./Test/RepoIMU/TStick/TStick_Test02_Trial1.csv";

    char resolved_path[PATH_MAX];
    const char* full_path = get_full_path(input_path, resolved_path, sizeof(resolved_path));

    size_t cnt    = 0;
    ekf_test_data = AHRS_LoadTestData(full_path, &cnt);
    if(ekf_test_data == NULL || cnt == 0)
    {
        exit(1);
    }

    for(size_t i = 0; i < count * reps; i++)
    {
        DSP_BENCH_GET_RUNTIME_US(ekf_bench_f(cnt), reps);
    }

    free(ekf_test_data);

    return 0;
}
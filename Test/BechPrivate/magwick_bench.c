#include "DSP_Benchmark.h"
#include "DSP_AHRS_Madgwick.h"

#include "AHRS/AHRS_TestUtils.h"

DSP_AHRS_Madgwick_Instance_f32 madgwick_filter;

DSP_AHRS_DataInstance_f32 madgwick_data;
AHRS_TestData_t* madgwick_test_data = NULL;

static inline void madgwick_bench_f(size_t cnt)
{
    DSP_AHRS_Madgwick_InitIMU_f32(&madgwick_filter, 1.0f);
    DSP_AHRS_DataInit_f32(&madgwick_data);

    for(size_t i = 0; i < cnt; i++)
    {
        DSP_AHRS_UpdateGyroData_f32(&madgwick_data, madgwick_test_data->GyroData);
        DSP_AHRS_UpdateAccData_f32(&madgwick_data, madgwick_test_data->AccData);
        // DSP_AHRS_UpdateMagData_f32(&madgwick_data, madgwick_test_data->MagData);

        DSP_AHRS_Madgwick_UpdateIMU_f32(&madgwick_filter, &madgwick_data, 0.01f);
    }
}

static inline int test_madgwick(size_t count)
{
    const size_t reps = 1000;

    const char* input_path = "./Test/RepoIMU/TStick/TStick_Test02_Trial1.csv";

    char resolved_path[PATH_MAX];
    const char* full_path = get_full_path(input_path, resolved_path, sizeof(resolved_path));

    size_t cnt         = 0;
    madgwick_test_data = AHRS_LoadTestData(full_path, &cnt);
    if(madgwick_test_data == NULL || cnt == 0)
    {
        exit(1);
    }

    for(size_t i = 0; i < count * reps; i++)
    {
        DSP_BENCH_GET_RUNTIME_US(madgwick_bench_f(cnt), reps);
    }

    free(madgwick_test_data);

    return 0;
}
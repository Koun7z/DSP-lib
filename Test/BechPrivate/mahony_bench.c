#include "DSP_Benchmark.h"
#include "DSP_AHRS_Mahony.h"

#include "AHRS/AHRS_TestUtils.h"

DSP_AHRS_Mahony_Instance_f32 mahony_filter;

DSP_AHRS_DataInstance_f32 mahony_data;
AHRS_TestData_t* mahony_test_data = NULL;

static inline void mahony_bench_f(size_t cnt)
{
    DSP_AHRS_Mahony_Init_f32(&mahony_filter, 1.0f, 0.3f);
    DSP_AHRS_DataInit_f32(&mahony_data);

    for(size_t i = 0; i < cnt; i++)
    {
        DSP_AHRS_UpdateGyroData_f32(&mahony_data, mahony_test_data[i].GyroData);
        DSP_AHRS_UpdateAccData_f32(&mahony_data, mahony_test_data[i].AccData);
        // DSP_AHRS_UpdateMagData_f32(&mahony_data, mahony_test_data[i].MagData);

        DSP_AHRS_Mahony_UpdateIMU_f32(&mahony_filter, &mahony_data, 0.01f);
    }
}

static inline int test_mahony(size_t count)
{
    const size_t reps = 1000;

    const char* input_path = "./Test/RepoIMU/TStick/TStick_Test02_Trial1.csv";

    char* full_path = get_full_path(input_path);

    size_t cnt       = 0;
    mahony_test_data = AHRS_LoadTestData(full_path, &cnt);
    if(mahony_test_data == NULL || cnt == 0)
    {
        exit(1);
    }
    printf("Loaded %zu test samples from %s\n", cnt, full_path);

    for(size_t i = 0; i < count * reps; i++)
    {
        DSP_BENCH_GET_RUNTIME_US(mahony_bench_f(cnt), reps);
    }

    free(full_path);
    free(mahony_test_data);

    return 0;
}
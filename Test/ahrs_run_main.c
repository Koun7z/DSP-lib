#include <stdio.h>
#include "AHRS/AHRS_TestUtils.h"
#include "DSP_AHRS_AQUA.h"
#include "DSP_AHRS_Mahony.h"
#include "DSP_AHRS_EKF.h"
#include "DSP_AHRS_Madgwick.h"

typedef struct
{
    void* ctx;
    void* (*init)(void);
    void (*update)(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt);
    char* out_path;
} filter_test_t;

static void* init_aqua_filter(void)
{
    DSP_AHRS_AQUA_Instance_f32* filter = malloc(sizeof(DSP_AHRS_AQUA_Instance_f32));
    DSP_AHRS_AQUA_InitIMU_f32(filter, 0.2f);
    DSP_AHRS_AQUA_SetAccCutoff_f32(filter, 0.1f, 0.2f);
    return filter;
}

static void update_aqua_filter(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_AHRS_AQUA_Instance_f32* filter = (DSP_AHRS_AQUA_Instance_f32*)ctx;
    DSP_AHRS_AQUA_UpdateIMU_f32(filter, data, dt);
}

static void* init_mahony_filter(void)
{
    DSP_AHRS_Mahony_Instance_f32* filter = malloc(sizeof(DSP_AHRS_Mahony_Instance_f32));
    DSP_AHRS_Mahony_Init_f32(filter, 1.0f, 0.3f);
    return filter;
}

static void update_mahony_filter(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_AHRS_Mahony_Instance_f32* filter = (DSP_AHRS_Mahony_Instance_f32*)ctx;
    DSP_AHRS_Mahony_UpdateIMU_f32(filter, data, dt);
}

static void* init_ekf_filter(void)
{
    DSP_AHRS_EKF_Instance_f32* filter = malloc(sizeof(DSP_AHRS_EKF_Instance_f32));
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
    DSP_AHRS_EKF_InitIMU_f32(filter, gyro_noise, acc_noise);
    return filter;
}

static void update_ekf_filter(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_AHRS_EKF_Instance_f32* filter = (DSP_AHRS_EKF_Instance_f32*)ctx;
    DSP_AHRS_EKF_UpdateIMU_f32(filter, data, dt);
}

static void* init_madgwick_filter(void)
{
    DSP_AHRS_Madgwick_Instance_f32* filter = malloc(sizeof(DSP_AHRS_Madgwick_Instance_f32));
    DSP_AHRS_Madgwick_InitIMU_f32(filter, 0.1f);
    return filter;
}

static void update_madgwick_filter(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_AHRS_Madgwick_Instance_f32* filter = (DSP_AHRS_Madgwick_Instance_f32*)ctx;
    DSP_AHRS_Madgwick_UpdateIMU_f32(filter, data, dt);
}

filter_test_t test_reg[] = {
    {NULL,     init_aqua_filter,     update_aqua_filter,     "python/data/ahrs_AQUA_Robo_output.csv"},
    {NULL,   init_mahony_filter,   update_mahony_filter,   "python/data/ahrs_mahony_Robo_output.csv"},
    {NULL,      init_ekf_filter,      update_ekf_filter,      "python/data/ahrs_ekf_Robo_output.csv"},
    {NULL, init_madgwick_filter, update_madgwick_filter, "python/data/ahrs_madgwick_Robo_output.csv"},
};

void run_filter_test(filter_test_t* filter, AHRS_TestData_t* test_data, size_t cnt, const char* src_file)
{
    DSP_AHRS_DataInstance_f32 data;
    DSP_AHRS_DataInit_f32(&data);

    char resolved_out_path[PATH_MAX];
    const char* out_file = get_full_path(filter->out_path, resolved_out_path, sizeof(resolved_out_path));
    FILE* fw             = fopen(out_file, "w");
    fprintf(fw, "# %s\n", src_file);

    filter->ctx = filter->init();

    float last_t = -test_data[1].t;
    memcpy(&data.AttitudeEstimate, &test_data[0].AttitudeReference, sizeof(DSP_Quaternion_f32));
    // DSP_AHRS_InitAttitude_IMU_f32(&data, test_data[0].AccData);

    for(size_t i = 0; i < cnt; i++)
    {
        DSP_AHRS_UpdateGyroData_f32(&data, test_data[i].GyroData);
        DSP_AHRS_UpdateAccData_f32(&data, test_data[i].AccData);
        DSP_AHRS_UpdateMagData_f32(&data, test_data[i].MagData);

        filter->update(filter->ctx, &data, test_data[i].t - last_t);
        last_t = test_data[i].t;
        fprintf(fw, "%.12f,%.12f,%.12f,%.12f\n", data.AttitudeEstimate.r, data.AttitudeEstimate.i,
                data.AttitudeEstimate.j, data.AttitudeEstimate.k);
    }


    printf("Bias x: %f, Bias y: %f, Bias z: %f\n", data.GyroBias[0], data.GyroBias[1], data.GyroBias[2]);
    printf("Test data written to: %s\n", out_file);

    free(filter->ctx);
    fclose(fw);
}

int main(int argc, char** argv)
{
    if(argc < 2)
    {
        printf("Error: No input file specified.\n");
        return 1;
    }

    const char* input_file = get_full_path(argv[1], NULL, 0);
    printf("Input file: %s\n", input_file);

    size_t cnt                 = 0;
    AHRS_TestData_t* test_data = AHRS_LoadTestData(input_file, &cnt);
    if(test_data == NULL || cnt == 0)
    {
        printf("Error: Failed to load test data from file: %s\n", input_file);
        return 1;
    }

    printf("Loaded %zu test data points\n", cnt);

    for(size_t i = 0; i < sizeof(test_reg) / sizeof(test_reg[0]); i++)
    {
        run_filter_test(&test_reg[i], test_data, cnt, input_file);
    }

    free(test_data);
    free(input_file);

    return 0;
}
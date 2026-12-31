#include "AHRS/AHRS_TestUtils.h"
#include "DSP_AHRS_AQUA.h"
#include "DSP_AHRS_Mahony.h"
#include "DSP_AHRS_EKF.h"
#include "DSP_AHRS_Madgwick.h"

#include <stdio.h>
#include <cjson/cJSON.h>
#include <sys/stat.h>

#define OUTPUT_PATH_BASE "./python/ahrs_tests/output/"

static bool print = false;

typedef struct filter_test_t filter_test_t;
typedef struct filter_test_t
{
    char output_file[PATH_MAX];

    cJSON* config;

    const char* name;

    void* ctx;

    void* (*init)(const cJSON* cfg);

    void (*update)(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt);
} filter_test_t;

static void* init_aqua_filter(const cJSON* cfg)
{
    float alpha       = cJSON_GetObjectItem(cfg, "alpha")->valuedouble;
    float cutoff_low  = cJSON_GetObjectItem(cfg, "acc_cutoff_low")->valuedouble;
    float cutoff_high = cJSON_GetObjectItem(cfg, "acc_cutoff_high")->valuedouble;

    DSP_AHRS_AQUA_Instance_f32* filter = malloc(sizeof(*filter));

    DSP_AHRS_AQUA_InitIMU_f32(filter, alpha);
    DSP_AHRS_AQUA_SetAccCutoff_f32(filter, cutoff_low, cutoff_high);

    return filter;
}

static void update_aqua_filter(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_AHRS_AQUA_Instance_f32* filter = (DSP_AHRS_AQUA_Instance_f32*)ctx;
    DSP_AHRS_AQUA_UpdateIMU_f32(filter, data, dt);
}

static void* init_mahony_filter(const cJSON* cfg)
{
    float kp = cJSON_GetObjectItem(cfg, "kp")->valuedouble;
    float ki = cJSON_GetObjectItem(cfg, "ki")->valuedouble;

    DSP_AHRS_Mahony_Instance_f32* filter = malloc(sizeof(*filter));

    DSP_AHRS_Mahony_Init_f32(filter, kp, ki);

    return filter;
}

static void update_mahony_filter(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_AHRS_Mahony_Instance_f32* filter = (DSP_AHRS_Mahony_Instance_f32*)ctx;
    DSP_AHRS_Mahony_UpdateIMU_f32(filter, data, dt);
}

static void* init_ekf_filter(const cJSON* cfg)
{
    DSP_AHRS_EKF_Instance_f32* filter = malloc(sizeof(*filter));

    float gyro_noise[9];
    float acc_noise[9];

    cJSON* gyro = cJSON_GetObjectItem(cfg, "gyro_noise");
    cJSON* acc  = cJSON_GetObjectItem(cfg, "acc_noise");

    for(int i = 0; i < 9; i++)
    {
        gyro_noise[i] = (float)cJSON_GetArrayItem(gyro, i)->valuedouble;

        acc_noise[i] = (float)cJSON_GetArrayItem(acc, i)->valuedouble;
    }

    // printf("EKF — gyro_noise:");
    // for(int i = 0; i < 9; i++)
    // {
    //     if(i % 3 == 0)
    //     {
    //         printf("\n");
    //     }
    //     printf(" %f", gyro_noise[i]);
    // }
    // printf("\n");

    // printf("EKF — acc_noise:");
    // for(int i = 0; i < 9; i++)
    // {
    //     if(i % 3 == 0)
    //     {
    //         printf("\n");
    //     }
    //     printf(" %f", acc_noise[i]);
    // }
    // printf("\n");

    DSP_AHRS_EKF_InitIMU_f32(filter, gyro_noise, acc_noise);

    return filter;
}

static void update_ekf_filter(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_AHRS_EKF_Instance_f32* filter = (DSP_AHRS_EKF_Instance_f32*)ctx;
    DSP_AHRS_EKF_UpdateIMU_f32(filter, data, dt);
}

static void* init_madgwick_filter(const cJSON* cfg)
{
    float beta = cJSON_GetObjectItem(cfg, "beta")->valuedouble;

    DSP_AHRS_Madgwick_Instance_f32* filter = malloc(sizeof(*filter));

    DSP_AHRS_Madgwick_InitIMU_f32(filter, beta);

    return filter;
}

static void update_madgwick_filter(void* ctx, DSP_AHRS_DataInstance_f32* data, float dt)
{
    DSP_AHRS_Madgwick_Instance_f32* filter = (DSP_AHRS_Madgwick_Instance_f32*)ctx;
    DSP_AHRS_Madgwick_UpdateIMU_f32(filter, data, dt);
}

filter_test_t test_reg[] = {
    {
     .name   = "aqua",
     .init   = init_aqua_filter,
     .update = update_aqua_filter,
     },

    {
     .name   = "mahony",
     .init   = init_mahony_filter,
     .update = update_mahony_filter,
     },

    {
     .name   = "ekf",
     .init   = init_ekf_filter,
     .update = update_ekf_filter,
     },

    {
     .name   = "madgwick",
     .init   = init_madgwick_filter,
     .update = update_madgwick_filter,
     },
};

void run_filter_test(filter_test_t* filter,
                     AHRS_TestData_t* test_data,
                     size_t cnt,
                     const char* test_out_dir,
                     const cJSON* filters_cfg)
{
    DSP_AHRS_DataInstance_f32 data;
    DSP_AHRS_DataInit_f32(&data);

    cJSON* filter_cfg = cJSON_GetObjectItem(filters_cfg, filter->name);

    char* out_file = cJSON_GetObjectItem(filter_cfg, "output")->valuestring;
    char full_out_file[PATH_MAX];
    snprintf(full_out_file, sizeof(full_out_file), "%s/%s", test_out_dir, out_file);

    FILE* fw = fopen(full_out_file, "w");


    filter->ctx = filter->init(filter_cfg);

    float last_t = -test_data[1].t;
    memcpy(&data.attitude_estimate, &test_data[0].AttitudeReference, sizeof(DSP_Quaternion_f32));

    if(DSP_QT_Norm_f32(&data.attitude_estimate) < 1e-6f)
    {
        data.attitude_estimate.r = 1.0f;
        data.attitude_estimate.i = 0.0f;
        data.attitude_estimate.j = 0.0f;
        data.attitude_estimate.k = 0.0f;
    }

    for(size_t i = 0; i < cnt; i++)
    {
        DSP_AHRS_UpdateGyroData_f32(&data, test_data[i].GyroData);
        DSP_AHRS_UpdateAccData_f32(&data, test_data[i].AccData);
        DSP_AHRS_UpdateMagData_f32(&data, test_data[i].MagData);

        filter->update(filter->ctx, &data, test_data[i].t - last_t);
        last_t = test_data[i].t;
        fprintf(fw, "%.12f,%.12f,%.12f,%.12f\n", data.attitude_estimate.r, data.attitude_estimate.i,
                data.attitude_estimate.j, data.attitude_estimate.k);
    }

    if(print)
    {
        printf("Bias x: %f, Bias y: %f, Bias z: %f\n", data.gyro_bias[0], data.gyro_bias[1], data.gyro_bias[2]);
    }
    free(filter->ctx);
    fclose(fw);
}

cJSON* read_json_cfg(const char* file_path)
{
    FILE* fp = fopen(file_path, "r");
    if(fp == NULL)
    {
        printf("Error: Failed to open file: %s\n", file_path);
        return NULL;
    }

    fseek(fp, 0, SEEK_END);
    long file_size = ftell(fp);
    fseek(fp, 0, SEEK_SET);

    char* buffer = malloc(file_size + 1);
    if(buffer == NULL)
    {
        printf("Error: Failed to allocate memory for file buffer\n");
        fclose(fp);
        return NULL;
    }

    fread(buffer, 1, file_size, fp);
    buffer[file_size] = '\0';

    fclose(fp);

    cJSON* json = cJSON_Parse(buffer);
    free(buffer);

    if(json == NULL)
    {
        printf("Error: Failed to parse JSON from file: %s\n", file_path);
        return NULL;
    }

    return json;
}

int main(int argc, char** argv)
{
    if(argc < 2)
    {
        printf("Error: No test config specified.\n");
        return 1;
    }

    char* cfg_file = get_full_path(argv[1]);

    cJSON* cfg = read_json_cfg(cfg_file);
    if(cfg == NULL)
    {
        exit(1);
    }

    cJSON* print_switch = cJSON_GetObjectItem(cfg, "print");
    if(print_switch && print_switch->type == cJSON_True)
    {
        print = true;
    }

    char* input_file = cJSON_GetObjectItem(cfg, "input")->valuestring;
    if(print)
    {
        printf("Input file: %s\n", input_file);
    }


    size_t cnt                 = 0;
    AHRS_TestData_t* test_data = AHRS_LoadTestData(input_file, &cnt);
    if(test_data == NULL || cnt == 0)
    {
        printf("Error: Failed to load test data from file: %s\n", input_file);
        return 1;
    }

    if(print)
    {
        printf("Loaded %zu test data points\n", cnt);
    }

    char* base_out_dir = get_full_path(OUTPUT_PATH_BASE);
    char* test_name    = cJSON_GetObjectItem(cfg, "name")->valuestring;

    char full_out_dir[PATH_MAX];
    snprintf(full_out_dir, sizeof(full_out_dir), "%s/%s", base_out_dir, test_name);
    if(print)
    {
        printf("Output directory: %s\n", full_out_dir);
    }

    char cmd[PATH_MAX];
    snprintf(cmd, sizeof(cmd), "mkdir -p -- %s", full_out_dir);
    system(cmd);

    cJSON* acc_scale_item = cJSON_GetObjectItem(cfg, "acc_scale");
    if(acc_scale_item != NULL)
    {
        float acc_scale = acc_scale_item->valuedouble;
        for(size_t i = 0; i < cnt; i++)
        {
            test_data[i].AccData[0] *= acc_scale;
            test_data[i].AccData[1] *= acc_scale;
            test_data[i].AccData[2] *= acc_scale;
        }
    }


    cJSON* filters = cJSON_GetObjectItem(cfg, "filters");
    for(size_t i = 0; i < sizeof(test_reg) / sizeof(test_reg[0]); i++)
    {
        cJSON* filter_cfg = cJSON_GetObjectItem(filters, test_reg[i].name);

        if(filter_cfg == NULL)
        {
            continue;
        }

        run_filter_test(&test_reg[i], test_data, cnt, full_out_dir, filters);
    }

    // Let the system clean up memory because im lazy
    return 0;
}
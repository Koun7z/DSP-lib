#ifndef AHRS_TESTUTILS_H__
#define AHRS_TESTUTILS_H__

#include "DSP_Quaternion.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <limits.h>
#include <libgen.h>
#include <errno.h>

typedef struct
{
    float t;
    float GyroData[3];
    float AccData[3];
    float MagData[3];

    DSP_Quaternion_f32 AttitudeReference;
} AHRS_TestData_t;


static inline char* get_full_path(const char* input_path)
{
#if defined(__unix__) || defined(__APPLE__)
    if(!input_path)
    {
        return NULL;
    }

    char* work = strdup(input_path);
    if(!work)
    {
        return NULL;
    }

    char* tail = strdup("");
    if(!tail)
    {
        free(work);
        return NULL;
    }

    while(1)
    {
        char* resolved = realpath(work, NULL);
        if(resolved)
        {
            size_t len   = strlen(resolved) + strlen(tail) + 2;
            char* result = malloc(len);

            if(result)
            {
                snprintf(result, len, "%s%s", resolved, tail);
            }

            free(resolved);
            free(work);
            free(tail);
            return result;
        }

        if(errno != ENOENT && errno != ENOTDIR)
        {
            break;
        }

        char* parent = strdup(work);
        if(!parent)
        {
            break;
        }

        char* base = strdup(basename(work));
        if(!base)
        {
            free(parent);
            break;
        }

        strcpy(work, dirname(parent));

        size_t new_tail_len = strlen(base) + strlen(tail) + 2;

        char* new_tail = malloc(new_tail_len);
        if(!new_tail)
        {
            free(parent);
            free(base);
            break;
        }

        snprintf(new_tail, new_tail_len, "/%s%s", base, tail);

        free(tail);
        tail = new_tail;

        free(parent);
        free(base);

        if(strcmp(work, "/") == 0)
        {
            char* resolved = realpath("/", NULL);

            size_t len   = strlen(resolved) + strlen(tail) + 1;
            char* result = malloc(len);

            if(result)
            {
                snprintf(result, len, "%s%s", resolved, tail);
            }

            free(resolved);
            free(work);
            free(tail);

            return result;
        }
    }

    free(work);
    free(tail);
    return NULL;
#else
    return strdup(input_path);
#endif
}


#define BUF_SIZE 4096
static inline int count_lines(FILE* file)
{
    char buf[BUF_SIZE];
    int counter = 0;
    for(;;)
    {
        size_t res = fread(buf, 1, BUF_SIZE, file);
        if(ferror(file))
        {
            return -1;
        }

        for(size_t i = 0; i < res; i++)
        {
            if(buf[i] == '\n')
            {
                counter++;
            }
        }

        if(feof(file))
        {
            break;
        }
    }

    return counter;
}

static inline AHRS_TestData_t* AHRS_LoadTestData(const char* path, size_t* out_cnt)
{
    FILE* f = fopen(path, "r");
    if(f == NULL)
    {
        return NULL;
    }
    int line_cnt = count_lines(f);

    fseek(f, 0, SEEK_SET);

    AHRS_TestData_t* data = malloc(sizeof(AHRS_TestData_t) * line_cnt);
    if(data == NULL)
    {
        fclose(f);
        return NULL;
    }

    const size_t header_lines = 2;

    char line[1024];
    for(size_t i = 0; i < header_lines; i++)
    {
        if(!fgets(line, sizeof(line), f))
        {
            free(data);
            fclose(f);
            return NULL;
        }
    }


    size_t cnt = 0;
    while(true)
    {
        float t;
        float qr, qi, qj, qk;
        float ax, ay, az;
        float gx, gy, gz;
        float mx, my, mz;


        int res = fscanf(f, "%f;%f;%f;%f;%f;%f;%f;%f;%f;%f;%f;%f;%f;%f", &t, &qr, &qi, &qj, &qk, &ax, &ay, &az, &gx,
                         &gy, &gz, &mx, &my, &mz);


        if(res != 14)
        {
            break;
        }

        data[cnt].t                   = t;
        data[cnt].AttitudeReference.r = qr;
        data[cnt].AttitudeReference.i = qi;
        data[cnt].AttitudeReference.j = qj;
        data[cnt].AttitudeReference.k = qk;
        data[cnt].GyroData[0]         = gx;
        data[cnt].GyroData[1]         = gy;
        data[cnt].GyroData[2]         = gz;
        data[cnt].AccData[0]          = ax;
        data[cnt].AccData[1]          = ay;
        data[cnt].AccData[2]          = az;
        data[cnt].MagData[0]          = mx;
        data[cnt].MagData[1]          = my;
        data[cnt].MagData[2]          = mz;
        cnt++;
    }

    fclose(f);

    *out_cnt = cnt;
    return data;
}

#endif /* AHRS_TESTUTILS_H__ */
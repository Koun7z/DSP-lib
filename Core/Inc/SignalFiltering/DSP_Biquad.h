#ifndef DSP_BIQUAD_H__
#define DSP_BIQUAD_H__

#include <stdint.h>

typedef struct
{
    float a[2];
    float b[3];
    float d[2];
} DSP_Biquad_RT_Instance_f32;

typedef struct
{
    double a[2];
    double b[3];
    double d[2];
} DSP_Biquad_RT_Instance_f64;

void DSP_Biquad_RT_Init_f32(DSP_Biquad_RT_Instance_f32* filter, const float b[3], const float a[2]);

float DSP_Biquad_RT_Update_f32(DSP_Biquad_RT_Instance_f32* filter, float x);

void DSP_Biquad_RT_Init_f64(DSP_Biquad_RT_Instance_f64* filter, const double b[3], const double a[2]);

double DSP_Biquad_RT_Update_f64(DSP_Biquad_RT_Instance_f64* filter, double x);

#endif

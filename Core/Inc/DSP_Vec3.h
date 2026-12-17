#ifndef DSP_VEC3_H__
#define DSP_VEC3_H__

#include "DSP_Constants.h"

#include <stddef.h>
#include <math.h>

static inline void DSP_Vec3_Copy_f32(float* __restrict dst, const float* __restrict src)
{
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
}

static inline float DSP_Vec3_Norm_f32(const float* vec)
{
    return sqrtf(vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2]);
}

static inline float DSP_Vec3_SquareNorm_f32(const float* vec)
{
    return vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2];
}

static inline float DSP_Vec3_Normalize_f32(float* vec)
{
    const float sq_norm = DSP_Vec3_SquareNorm_f32(vec);

    if(sq_norm < DSP_NORM_EPSILON_F32 * DSP_NORM_EPSILON_F32)
    {
        vec[0] = 0.0f;
        vec[1] = 0.0f;
        vec[2] = 0.0f;
        return 0.0f;
    }

    const float norm     = sqrtf(sq_norm);
    const float inv_norm = 1.0f / norm;
    vec[0]              *= inv_norm;
    vec[1]              *= inv_norm;
    vec[2]              *= inv_norm;

    return norm;
}

static inline void DSP_Vec3_Scale_f32(float* vec, float s)
{
    vec[0] *= s;
    vec[1] *= s;
    vec[2] *= s;
}

static inline float DSP_Vec3_Dot_f32(const float* a, const float* b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void DSP_Vec3_Cross_f32(float* __restrict result, const float* a, const float* b)
{
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

/*
** Double precision implementations
*/

static inline void DSP_Vec3_Copy_f64(double* __restrict dst, const double* __restrict src)
{
    dst[0] = src[0];
    dst[1] = src[1];
    dst[2] = src[2];
}

static inline double DSP_Vec3_Norm_f64(const double* vec)
{
    return sqrt(vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2]);
}

static inline double DSP_Vec3_SquareNorm_f64(const double* vec)
{
    return vec[0] * vec[0] + vec[1] * vec[1] + vec[2] * vec[2];
}

static inline double DSP_Vec3_Normalize_f64(double* vec)
{
    const double sq_norm = DSP_Vec3_SquareNorm_f64(vec);

    if(sq_norm < DSP_NORM_EPSILON_F64 * DSP_NORM_EPSILON_F64)
    {
        vec[0] = 0.0;
        vec[1] = 0.0;
        vec[2] = 0.0;
        return 0.0;
    }

    const double norm     = sqrt(sq_norm);
    const double inv_norm = 1.0 / norm;
    vec[0]               *= inv_norm;
    vec[1]               *= inv_norm;
    vec[2]               *= inv_norm;

    return norm;
}

static inline void DSP_Vec3_Scale_f64(double* vec, double s)
{
    vec[0] *= s;
    vec[1] *= s;
    vec[2] *= s;
}

static inline double DSP_Vec3_Dot_f64(const double* a, const double* b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static inline void DSP_Vec3_Cross_f64(double* __restrict result, const double* a, const double* b)
{
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

#endif /* DSP_VEC3_H__ */
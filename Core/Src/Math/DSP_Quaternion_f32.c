//
// Created by pwoli on 18.03.2025.
//

#include "DSP_Constants.h"
#include "DSP_Quaternion.h"

#include <math.h>

#define QT_90DEG_SINGULARITY_THRESHOLD 0.2f

float DSP_QT_Norm_f32(const DSP_Quaternion_f32* q)
{
    return sqrtf(q->r * q->r + q->i * q->i + q->j * q->j + q->k * q->k);
}

float DSP_QT_Normalize_f32(DSP_Quaternion_f32* dst, const DSP_Quaternion_f32* q)
{
    const float sq_norm = q->r * q->r + q->i * q->i + q->j * q->j + q->k * q->k;

    if(sq_norm < (DSP_NORM_EPSILON_F32 * DSP_NORM_EPSILON_F32))
    {
        dst->r = 0.0f;
        dst->i = 0.0f;
        dst->j = 0.0f;
        dst->k = 0.0f;
        return 0.0f;
    }
    const float norm     = sqrtf(sq_norm);
    const float inv_norm = 1.0f / norm;

    dst->r = q->r * inv_norm;
    dst->i = q->i * inv_norm;
    dst->j = q->j * inv_norm;
    dst->k = q->k * inv_norm;

    return norm;
}

void DSP_QT_RotateVector_f32(float* dst, const float* v, const DSP_Quaternion_f32* q)
{
    const float x = v[0];
    const float y = v[1];
    const float z = v[2];

    const float r = q->r;
    const float i = q->i;
    const float j = q->j;
    const float k = q->k;

    const float c1 = j * z - k * y + r * x;
    const float c2 = k * x - i * z + r * y;
    const float c3 = i * y - j * x + r * z;

    dst[0] = x + 2.0f * (j * c3 - k * c2);
    dst[1] = y + 2.0f * (k * c1 - i * c3);
    dst[2] = z + 2.0f * (i * c2 - j * c1);
}

void DSP_QT_RotateVectorInv_f32(float* dst, const float* v, const DSP_Quaternion_f32* q)
{
    const float x = v[0];
    const float y = v[1];
    const float z = v[2];

    const float r = q->r;
    const float i = -q->i;
    const float j = -q->j;
    const float k = -q->k;

    const float c1 = j * z - k * y + r * x;
    const float c2 = k * x - i * z + r * y;
    const float c3 = i * y - j * x + r * z;

    dst[0] = x + 2.0f * (j * c3 - k * c2);
    dst[1] = y + 2.0f * (k * c1 - i * c3);
    dst[2] = z + 2.0f * (i * c2 - j * c1);
}

// TODO: Untested, most likely broken
void DSP_QT_EulerAngles_f32(float* eulerAngles, const DSP_Quaternion_f32* q)
{
    const float sing = q->i * q->j + q->k * q->r;

    if(sing > QT_90DEG_SINGULARITY_THRESHOLD)
    {
        eulerAngles[2] = 2.0f * atan2f(q->i, q->r);
        eulerAngles[1] = PI_F32 / 2.0f;
        eulerAngles[0] = 0.0f;
        return;
    }
    if(sing < -QT_90DEG_SINGULARITY_THRESHOLD)
    {
        eulerAngles[2] = -2.0f * atan2f(q->i, q->r);
        eulerAngles[1] = PI_F32 / 2.0f;
        eulerAngles[0] = 0.0f;
        return;
    }

    const float sq_qt = 2.0f * (q->r * q->j - q->i * q->k);

    eulerAngles[0] = atan2f(2.0f * (q->r * q->i + q->j * q->k), 1 - 2 * (q->i * q->i + q->j * q->j));
    eulerAngles[1] = -PI_F32 / 2.0f + 2.0f * atan2f(sqrtf(1.0f + sq_qt), sqrtf(1.0f - sq_qt));
    eulerAngles[2] = atan2f(2.0f * (q->r * q->k + q->i * q->j), 1.0f - 2.0f * (q->j * q->j + q->k * q->k));
}

void DSP_QT_EulerToQuaternion_f32(DSP_Quaternion_f32* q, const float* eulerAngles)
{
    const float cosX = cosf(eulerAngles[0] * 0.5f);
    const float sinX = sinf(eulerAngles[0] * 0.5f);
    const float cosY = cosf(eulerAngles[1] * 0.5f);
    const float sinY = sinf(eulerAngles[1] * 0.5f);
    const float cosZ = cosf(eulerAngles[2] * 0.5f);
    const float sinZ = sinf(eulerAngles[2] * 0.5f);

    q->r = cosX * cosY * cosZ + sinX * sinY * sinZ;
    q->i = sinX * cosY * cosZ - cosX * sinY * sinZ;
    q->j = cosX * sinY * cosZ + sinX * cosY * sinZ;
    q->k = cosX * cosY * sinZ - sinX * sinY * cosZ;
}

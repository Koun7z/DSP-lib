//
// Created by pwoli on 18.03.2025.
//

#include "DSP_Constants.h"
#include "DSP_Quaternion.h"

#include <math.h>

float DSP_QT_Norm_f32(const DSP_Quaternion_f32* q)
{
    return sqrtf(q->r * q->r + q->i * q->i + q->j * q->j + q->k * q->k);
}

float DSP_QT_Normalize_f32(DSP_Quaternion_f32* q)
{
    const float sq_norm = q->r * q->r + q->i * q->i + q->j * q->j + q->k * q->k;

    if(sq_norm < (DSP_NORM_EPSILON_F32 * DSP_NORM_EPSILON_F32))
    {
        q->r = 0.0f;
        q->i = 0.0f;
        q->j = 0.0f;
        q->k = 0.0f;
        return 0.0f;
    }
    const float norm     = sqrtf(sq_norm);
    const float inv_norm = 1.0f / norm;

    q->r *= inv_norm;
    q->i *= inv_norm;
    q->j *= inv_norm;
    q->k *= inv_norm;

    return norm;
}

void DSP_QT_RotateVector_f32(float* v, const DSP_Quaternion_f32* q)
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

    v[0] = x + 2.0f * (j * c3 - k * c2);
    v[1] = y + 2.0f * (k * c1 - i * c3);
    v[2] = z + 2.0f * (i * c2 - j * c1);
}

void DSP_QT_RotateVectorInv_f32(float* v, const DSP_Quaternion_f32* q)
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

    v[0] = x + 2.0f * (j * c3 - k * c2);
    v[1] = y + 2.0f * (k * c1 - i * c3);
    v[2] = z + 2.0f * (i * c2 - j * c1);
}

void DSP_QT_EulerAngles_ZYX_f32(float* eulerAngles, const DSP_Quaternion_f32* q)
{
    const float w = q->r;
    const float x = q->i;
    const float y = q->j;
    const float z = q->k;

    /* R = Rz(yaw) * Ry(pitch) * Rx(roll) */

    /* Roll (x-axis rotation) */
    const float sinr_cosp = 2.0f * (w * x + y * z);
    const float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    eulerAngles[0]        = atan2f(sinr_cosp, cosr_cosp);

    /* Pitch (y-axis rotation) */
    const float sinp = 2.0f * (w * y - z * x);
    if(sinp >= 1.0f)
    {
        eulerAngles[1] = M_PI_2;
    }
    else if(sinp <= -1.0f)
    {
        eulerAngles[1] = -M_PI_2;
    }
    else
    {
        eulerAngles[1] = asinf(sinp);
    }

    /* Yaw (z-axis rotation) */
    const float siny_cosp = 2.0f * (w * z + x * y);
    const float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    eulerAngles[2]        = atan2f(siny_cosp, cosy_cosp);
}

void DSP_QT_EulerAngles_XYZ_f32(float* eulerAngles, const DSP_Quaternion_f32* q)
{
    const float w = q->r;
    const float x = q->i;
    const float y = q->j;
    const float z = q->k;

    /* R = Rx(roll) * Ry(pitch) * Rz(yaw)
     *
     *     | cp*cy             -cp*sy             sp     |
     * R = | cr*sy+sr*sp*cy     cr*cy-sr*sp*sy   -sr*cp  |
     *     | sr*sy-cr*sp*cy     sr*cy+cr*sp*sy    cr*cp  |
     */

    /* Roll (x-axis rotation) */
    const float sinr_cosp = 2.0f * (w * x - y * z);
    const float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    eulerAngles[0]        = atan2f(sinr_cosp, cosr_cosp);

    /* Pitch (y-axis rotation)  */
    const float sinp = 2.0f * (w * y + x * z);
    if(sinp >= 1.0f)
    {
        eulerAngles[1] = M_PI_2;
    }
    else if(sinp <= -1.0f)
    {
        eulerAngles[1] = -M_PI_2;
    }
    else
    {
        eulerAngles[1] = asinf(sinp);
    }

    /* Yaw (z-axis rotation) */
    const float siny_cosp = 2.0f * (w * z - x * y);
    const float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    eulerAngles[2]        = atan2f(siny_cosp, cosy_cosp);
}

void DSP_QT_EulerToQuaternion_ZYX_f32(DSP_Quaternion_f32* q, const float* eulerAngles)
{
    /* q = qz(yaw) * qy(pitch) * qx(roll) */
    const float cr = cosf(eulerAngles[0] * 0.5f);
    const float sr = sinf(eulerAngles[0] * 0.5f);
    const float cp = cosf(eulerAngles[1] * 0.5f);
    const float sp = sinf(eulerAngles[1] * 0.5f);
    const float cy = cosf(eulerAngles[2] * 0.5f);
    const float sy = sinf(eulerAngles[2] * 0.5f);

    q->r = cr * cp * cy + sr * sp * sy;
    q->i = sr * cp * cy - cr * sp * sy;
    q->j = cr * sp * cy + sr * cp * sy;
    q->k = cr * cp * sy - sr * sp * cy;
}

void DSP_QT_EulerToQuaternion_XYZ_f32(DSP_Quaternion_f32* q, const float* eulerAngles)
{
    /* q = qx(roll) * qy(pitch) * qz(yaw) */
    const float cr = cosf(eulerAngles[0] * 0.5f);
    const float sr = sinf(eulerAngles[0] * 0.5f);
    const float cp = cosf(eulerAngles[1] * 0.5f);
    const float sp = sinf(eulerAngles[1] * 0.5f);
    const float cy = cosf(eulerAngles[2] * 0.5f);
    const float sy = sinf(eulerAngles[2] * 0.5f);

    q->r = cr * cp * cy - sr * sp * sy;
    q->i = sr * cp * cy + cr * sp * sy;
    q->j = cr * sp * cy - sr * cp * sy;
    q->k = cr * cp * sy + sr * sp * cy;
}
#include "DSP_Matrix.h"

#include <string.h>
#include <math.h>

void DSP_Matrix_Multiply_f32(float* __restrict result,
                             const float* A,
                             size_t rowsA,
                             size_t colsA,
                             const float* B,
                             size_t colsB)
{
    memset(result, 0.0f, rowsA * colsB * sizeof(float));

    for(size_t i = 0; i < rowsA; i++)
    {
        for(size_t k = 0; k < colsA; k++)
        {
            for(size_t j = 0; j < colsB; j++)
            {
                result[i * colsB + j] += A[i * colsA + k] * B[k * colsB + j];
            }
        }
    }
}

void DSP_Matrix_MultiplyTransposed_f32(float* __restrict result,
                                       const float* A,
                                       size_t rowsA,
                                       size_t colsA,
                                       const float* B,
                                       size_t colsB)
{
    for(size_t i = 0; i < rowsA; i++)
    {
        for(size_t j = 0; j < colsB; j++)
        {
            float sum = 0.0f;

            for(size_t k = 0; k < colsA; k++)
            {
                sum += A[i * colsA + k] * B[j * colsA + k];
            }

            result[i * colsB + j] = sum;
        }
    }
}

// TODO: bench this one on STM32 as well
void DSP_Matrix_SandwichMultiply_f32(float* __restrict result,
                                     const float* __restrict A,
                                     const float* __restrict B,
                                     size_t M,
                                     size_t N)
{
    memset(result, 0, M * M * sizeof(float));

#define KB 8

    for(size_t i = 0; i < M; i++)
    {
        const float* Ai = &A[i * N];

        for(size_t kk = 0; kk < N; kk += KB)
        {
            float AB[KB] = {0};

            for(size_t t = 0; t < N; t++)
            {
                float a_it      = Ai[t];
                const float* Bt = &B[t * N + kk];

                for(size_t u = 0; u < KB && (kk + u) < N; u++)
                {
                    AB[u] += a_it * Bt[u];
                }
            }

            for(size_t j = 0; j < M; j++)
            {
                float* rij      = &result[i * M + j];
                const float* Aj = &A[j * N + kk];

                for(size_t u = 0; u < KB && (kk + u) < N; u++)
                {
                    *rij += AB[u] * Aj[u];
                }
            }
        }
    }
}

void DSP_Matrix_Transpose_f32(float* __restrict result, const float* __restrict M, size_t rows, size_t cols)
{
    for(size_t i = 0; i < rows; i++)
    {
        for(size_t j = 0; j < cols; j++)
        {
            result[j * rows + i] = M[i * cols + j];
        }
    }
}

void DSP_Matrix_TransposeInplace_f32(float* A, size_t N)
{
    for(size_t i = 0; i < N; i++)
    {
        for(size_t j = 0; j < i; j++)
        {
            float temp   = A[i * N + j];
            A[i * N + j] = A[j * N + i];
            A[j * N + i] = temp;
        }
    }
}

int DSP_Matrix_LUPDecompose_f32(float* __restrict A, size_t N, float tol, size_t* __restrict P)
{
    size_t i_max;

    for(size_t i = 0; i < N; i++)
    {
        P[i] = i;
    }
    P[N] = 0;

    for(size_t i = 0; i < N; i++)
    {
        float max_A = 0.0f;

        i_max = i;

        for(size_t k = i; k < N; k++)
        {
            float abs_A = fabsf(A[k * N + i]);
            if(abs_A > max_A)
            {
                max_A = abs_A;
                i_max = k;
            }
        }

        if(max_A < tol)
        {
            return 1;  // failure, matrix is degenerate
        }

        if(i_max != i)
        {
            const size_t tmp = P[i];
            P[i]             = P[i_max];
            P[i_max]         = tmp;

            DSP_Matrix_SwapRows_f32(A, i, i_max, N);

            // counting pivots
            P[N]++;
        }

        for(size_t j = i + 1; j < N; j++)
        {
            A[j * N + i] /= A[i * N + i];

            for(size_t k = i + 1; k < N; k++)
            {
                A[j * N + k] -= A[j * N + i] * A[i * N + k];
            }
        }
    }

    return 0;
}

void DSP_Matrix_LUPSolve_f32(const float* LU, const size_t* P, float* __restrict x, const float* b, size_t N)
{
    for(size_t i = 0; i < N; i++)
    {
        x[i] = b[P[i]];

        for(size_t k = 0; k < i; k++)
        {
            x[i] -= LU[i * N + k] * x[k];
        }
    }

    for(int i = N - 1; i >= 0; i--)
    {
        for(size_t k = i + 1; k < N; k++)
        {
            x[i] -= LU[i * N + k] * x[k];
        }

        x[i] /= LU[i * N + i];
    }
}

void DSP_Matrix_LUPRightSolve_f32(const float* LU, const size_t* P, float* __restrict x, const float* b, size_t N)
{
    for(size_t j = 0; j < N; j++)
    {
        x[P[j]] = b[j];
        for(size_t i = 0; i < j; i++)
        {
            x[P[j]] -= x[P[i]] * LU[i * N + j];
        }
        x[P[j]] /= LU[j * N + j];
    }

    for(int j = N - 2; j >= 0; j--)
    {
        for(size_t i = j + 1; i < N; i++)
        {
            x[P[j]] -= x[P[i]] * LU[i * N + j];
        }
    }
}

void DSP_Matrix_LUPInvert_f32(float* __restrict IA, const float* LU, const size_t* P, size_t N)
{
    for(size_t j = 0; j < N; j++)
    {
        for(size_t i = 0; i < N; i++)
        {
            IA[i * N + j] = (P[i] == j ? 1.0f : 0.0f);

            for(size_t k = 0; k < i; k++)
            {
                IA[i * N + j] -= LU[i * N + k] * IA[k * N + j];
            }
        }

        for(int i = N - 1; i >= 0; i--)
        {
            for(size_t k = i + 1; k < N; k++)
            {
                IA[i * N + j] -= LU[i * N + k] * IA[k * N + j];
            }

            IA[i * N + j] /= LU[i * N + i];
        }
    }
}

float DSP_Matrix_LUPDeterminant_f32(const float* LU, const size_t* P, size_t N)
{
    float det = LU[0 * N + 0];

    for(size_t i = 1; i < N; i++)
    {
        det *= LU[i * N + i];
    }

    return P[N] % 2 == 0 ? det : -det;
}
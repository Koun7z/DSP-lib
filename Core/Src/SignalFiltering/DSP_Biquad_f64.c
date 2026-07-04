#include "DSP_Biquad.h"
#include "DSP_Assert.h"

void DSP_Biquad_RT_Init_f64(DSP_Biquad_RT_Instance_f64* filter, const double b[3], const double a[2])
{
    DSP_ASSERT(filter && b && a);

    filter->b[0] = b[0];
    filter->b[1] = b[1];
    filter->b[2] = b[2];

    filter->a[0] = a[0];
    filter->a[1] = a[1];

    filter->d[0] = 0.0;
    filter->d[1] = 0.0;
}

double DSP_Biquad_RT_Update_f64(DSP_Biquad_RT_Instance_f64* filter, double x)
{
    DSP_ASSERT(filter);

    double y     = filter->b[0] * x + filter->d[0];
    filter->d[0] = filter->b[1] * x + filter->d[1] - filter->a[0] * y;
    filter->d[1] = filter->b[2] * x - filter->a[1] * y;

    return y;
}
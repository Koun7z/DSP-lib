#include <stdio.h>

#include "DSP_Matrix.h"
#include "DSP_Benchmark.h"

#include "BechPrivate/magwick_bench.c"
#include "BechPrivate/ekf_bench.c"
#include "BechPrivate/aqua_bench.c"
#include "BechPrivate/mahony_bench.c"

// File for local testing integrated into the test build system.
// Run code in this file with ./run_tests.sh --bench

int main()
{
    printf("Hello, DSP library!\n");
    dsp_bench_init();

    struct timespec t1, t2;
    long min_delta = LONG_MAX;

    for(int i = 0; i < 1000000; i++)
    {
        clock_gettime(CLOCK_MONOTONIC, &t1);
        clock_gettime(CLOCK_MONOTONIC, &t2);

        long delta = (t2.tv_sec - t1.tv_sec) * 1000000000L + (t2.tv_nsec - t1.tv_nsec);

        if(delta > 0 && delta < min_delta)
            min_delta = delta;
    }

    printf("Smallest observed delta: %ld ns\n", min_delta);

    const char* input_path = "./Test/RepoIMU/TStick/TStick_Test02_Trial1.csv";
    test_mahony(5, input_path);
    test_aqua(5, input_path);
    test_madgwick(5, input_path);
    test_ekf(5, input_path);

    return 0;
}
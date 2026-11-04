#include <stdio.h>

#include "DSP_Matrix.h"
#include "DSP_Benchmark.h"

#include "BechPrivate/magwick_bench.c"

// File for local testing integrated into the test build system.
// Run code in this file with ./run_tests.sh --bench

int main()
{
    printf("Hello, DSP library!\n");
    dsp_bench_init();

    return test_madgwick();
}
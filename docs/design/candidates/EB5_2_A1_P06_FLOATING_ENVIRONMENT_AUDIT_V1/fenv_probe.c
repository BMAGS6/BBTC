/**
 * @file fenv_probe.c
 * @brief Research-only P06 dynamic floating-point environment probe.
 *
 * Tests real arithmetic at runtime under each rounding mode, rather than
 * assuming fegetround() alone makes a compiler honor the environment.
 * This is not a public BBTC API and does not establish libm-wide guarantees.
 */
#if defined(__clang__)
#pragma STDC FENV_ACCESS ON
#endif

#include <fenv.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int
verify_mode(int mode, const char* name)
{
    if (fesetround(mode) != 0 || fegetround() != mode)
    {
        fprintf(stderr, "FAIL: rounding mode unavailable: %s\n", name);
        return 1;
    }

    /* Exact halfway ties above 1.0 in each native binary family. */
    volatile float f_one = 1.0f;
    volatile float f_half = 0x1p-24f;
    volatile double d_one = 1.0;
    volatile double d_half = 0x1p-53;
    volatile long double l_one = 1.0L;
    volatile long double l_half = 0x1p-64L;

    volatile float f_result = f_one + f_half;
    volatile double d_result = d_one + d_half;
    volatile long double l_result = l_one + l_half;

    float expected_f = 1.0f;
    double expected_d = 1.0;
    long double expected_l = 1.0L;

    if (mode == FE_UPWARD)
    {
        expected_f = nextafterf(1.0f, INFINITY);
        expected_d = nextafter(1.0, INFINITY);
        expected_l = nextafterl(1.0L, INFINITY);
    }

    if (f_result != expected_f || d_result != expected_d || l_result != expected_l)
    {
        fprintf(stderr, "FAIL: arithmetic ignores %s: float=%a double=%a long_double=%La\n",
                name, (double)f_result, (double)d_result, l_result);
        return 2;
    }

    printf("PASS,mode,%s,float=%a,double=%a,long_double=%La\n",
           name, (double)f_result, (double)d_result, l_result);
    return 0;
}

int
main(void)
{
    const int original = fegetround();
    if (original != FE_TONEAREST)
    {
        fputs("FAIL: execution must start under FE_TONEAREST\n", stderr);
        return EXIT_FAILURE;
    }
    if (FLT_RADIX != 2 || FLT_MANT_DIG != 24 || DBL_MANT_DIG != 53 ||
        LDBL_MANT_DIG != 64 || sizeof(float) != 4 ||
        sizeof(double) != 8 || sizeof(long double) != 16)
    {
        fputs("FAIL: test requires native x86-64 binary32/64/x87 formats\n", stderr);
        return EXIT_FAILURE;
    }

    printf("PROFILE,radix=%d,float=%d,double=%d,long_double=%d,long_double_bytes=%zu\n",
           FLT_RADIX, FLT_MANT_DIG, DBL_MANT_DIG, LDBL_MANT_DIG, sizeof(long double));

    int status = verify_mode(FE_TONEAREST, "nearest");
    if (status == 0)
        status = verify_mode(FE_UPWARD, "upward");
    if (status == 0)
        status = verify_mode(FE_DOWNWARD, "downward");
    if (status == 0)
        status = verify_mode(FE_TOWARDZERO, "towardzero");

    if (fesetround(original) != 0 || fegetround() != original)
    {
        fputs("FAIL: unable to restore initial rounding mode\n", stderr);
        return EXIT_FAILURE;
    }
    if (status != 0)
        return EXIT_FAILURE;

    puts("PASS: native float/double/long-double midpoint rounding tracks all four modes");
    puts("NOTE: runtime midpoint evidence, not FENV_ACCESS or libm-wide proof");
    return EXIT_SUCCESS;
}

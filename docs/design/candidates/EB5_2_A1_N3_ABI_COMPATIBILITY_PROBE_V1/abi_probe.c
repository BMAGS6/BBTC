/**
 * @file abi_probe.c
 * @brief Research-only C23 long-double / C-library ABI compatibility probe.
 *
 * @details This does NOT alter floating-point representation at runtime.
 * Different -mlong-double-* flags may be incompatible with the host libc ABI.
 * A compiler accepting a flag is not evidence that libm, printf or strtold
 * respect the resulting calling convention. Independent exact-rational Python
 * verification is mandatory before labeling a configuration qualified.
 */
#include <errno.h>
#include <fenv.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifdef __FAST_MATH__
#error "BBTC A1-N3 ABI experiment prohibits -ffast-math"
#endif

static int self_test(void)
{
    if (FLT_RADIX != 2 || fegetround() != FE_TONEAREST)
        return 10;

    if (LDBL_MANT_DIG < 24 || LDBL_MANT_DIG > 192)
        return 11;

    const long double one = 1.0L;
    const long double half_three = 1.5L;
    const long double epsilon = LDBL_EPSILON;
    const long double above = nextafterl(one, 2.0L);
    const long double below = nextafterl(one, 0.0L);

    if (!(above > one && below < one &&
          above == one + epsilon &&
          nextafterl(above, 0.0L) == one))
        return 12;

    int exponent = 0;
    const long double fraction = frexpl(half_three, &exponent);
    if (fraction != 0.75L || exponent != 1)
        return 13;

    errno = 0;
    char* end = NULL;
    const long double parsed = strtold("1.5", &end);
    if (end == NULL || *end != '\0' || errno != 0 || parsed != half_three)
        return 14;

    volatile long double x = one + epsilon;
    volatile long double y = one - epsilon;
    const long double fused = fmal(x, y, -one);
    if (fused != -(epsilon * epsilon))
        return 15;

    if (!(signbit(-0.0L) && !signbit(0.0L)))
        return 16;

    /* Print format is *also* an ABI boundary, independently checked in Python. */
    printf("PROFILE,%d,%d,%d,%d,%zu,%d,%d\n", FLT_RADIX,
           FLT_MANT_DIG, DBL_MANT_DIG, LDBL_MANT_DIG, sizeof(long double),
           LDBL_MIN_EXP, LDBL_MAX_EXP);
    printf("HEX,one,%La\n", one);
    printf("HEX,half_three,%La\n", half_three);
    printf("HEX,epsilon,%La\n", epsilon);
    printf("HEX,above,%La\n", above);
    printf("HEX,below,%La\n", below);
    printf("HEX,fraction,%La\n", fraction);
    printf("HEX,parsed,%La\n", parsed);
    printf("HEX,fused,%La\n", fused);
    printf("ROUNDING,nearest\n");
    return 0;
}

int main(void)
{
    const int result = self_test();
    if (result != 0)
    {
        fprintf(stderr, "ABI_SELFTEST_FAILURE,%d\n", result);
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}

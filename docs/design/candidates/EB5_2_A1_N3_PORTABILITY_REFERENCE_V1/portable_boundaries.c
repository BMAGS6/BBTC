/**
 * @file portable_boundaries.c
 * @brief Research-only exact-native USSA76 layer selection reference.
 *
 * @details The exact mathematical test at a geopotential boundary H_b is
 *
 *     z >= (R * H_b) / (R - H_b)
 *
 * Equivalently, for exact *represented* binary z,
 *
 *     (R - H_b) * z >= R * H_b.
 *
 * The latter is decided with bounded unsigned-integer arithmetic. The native
 * significand is extracted, one exact binary digit at a time, through frexp
 * and operations by 2.0. No binary storage layout, 80-bit extended encoding,
 * __int128, arbitrary-precision library, or float-family demotion is used.
 *
 * Scientific provenance: U.S. Standard Atmosphere, 1976; geometric-to-
 * geopotential relation with R = 6'356'766 m and geopotential boundaries
 * 11, 20, 32, 47, 51, and 71 km. Exact-input inclusivity was approved in
 * BBTC A1-N2D D02. The candidate does not calculate physical atmosphere.
 *
 * Limitations: radix-two types only, significand <= 192 binary digits;
 * finite z within [0, 86'000] m; FE_TONEAREST for the surrounding numerical
 * evaluator. No hidden global mutable state, allocations, or I/O except this
 * standalone probe's deliberate stdout reports. Never use -ffast-math.
 */
#include <float.h>
#include <fenv.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#ifdef __FAST_MATH__
#error "A1-N3 scientific experiment forbids -ffast-math"
#endif

#define EARTH_RADIUS_M 6'356'766U
#define BIG_WORDS 12U
#define MAX_SIGNIFICAND_BITS 192U
#define LAYER_COUNT 6U
#define MAX_THRESHOLD_ADJUSTMENTS 4096U

static const uint32_t layer_geopotential_m[LAYER_COUNT] =
{
    11'000U, 20'000U, 32'000U, 47'000U, 51'000U, 71'000U
};

/** @brief Little-endian, bounded 384-bit unsigned integer. */
typedef struct big_uint_t
{
    uint32_t word[BIG_WORDS];
} big_uint_t;

/** @brief Shift one bit and append one binary digit; false on overflow. */
static bool big_append_bit(big_uint_t* n, uint32_t digit)
{
    uint32_t carry = digit;

    for (unsigned i = 0U; i < BIG_WORDS; ++i)
    {
        const uint32_t next = n->word[i] >> 31;
        n->word[i] = (n->word[i] << 1) | carry;
        carry = next;
    }

    return carry == 0U;
}

/** @brief Construct an integer constant without intermediate FP rounding. */
static big_uint_t big_from_u64(uint64_t n)
{
    big_uint_t result = {0};
    result.word[0] = (uint32_t)n;
    result.word[1] = (uint32_t)(n >> 32);
    return result;
}

/** @brief Multiply by a bounded positive integer, detecting overflow. */
static bool big_multiply_u32(big_uint_t* n, uint32_t multiplier)
{
    uint64_t carry = 0U;

    for (unsigned i = 0U; i < BIG_WORDS; ++i)
    {
        const uint64_t product = (uint64_t)n->word[i] * multiplier + carry;
        n->word[i] = (uint32_t)product;
        carry = product >> 32;
    }

    return carry == 0U;
}

static bool big_shift_left(big_uint_t* n, unsigned count)
{
    for (unsigned i = 0U; i < count; ++i)
    {
        if (!big_append_bit(n, 0U))
            return false;
    }

    return true;
}

/** @return Negative, zero or positive for a compared with b. */
static int big_compare(const big_uint_t* a, const big_uint_t* b)
{
    for (unsigned i = BIG_WORDS; i-- > 0U;)
    {
        if (a->word[i] < b->word[i])
            return -1;

        if (a->word[i] > b->word[i])
            return 1;
    }

    return 0;
}

/**
 * @brief Exact integer comparison of one native binary input to a boundary.
 *
 * For native z = mantissa_integer * 2^shift and the source integers R, H:
 * compare mantissa_integer*(R-H)*2^shift with R*H. For negative shift,
 * move the exact power-of-two factor to the other side. No floating-point
 * product or division is used in the decision.
 *
 * Caller supplies a nonnegative finite z >= 10'000 m, whose binary exponent
 * is therefore bounded regardless of the type's subnormal exponent range.
 * The bigint capacity covers p <= 192 binary digits and all six boundaries.
 */
static int compare_significand_to_boundary(const big_uint_t* significand,
                                           int shift, uint32_t boundary_h_m)
{
    big_uint_t lhs = *significand;
    big_uint_t rhs = big_from_u64((uint64_t)EARTH_RADIUS_M * boundary_h_m);

    if (!big_multiply_u32(&lhs, EARTH_RADIUS_M - boundary_h_m))
        return -2;

    if (shift >= 0)
    {
        if (!big_shift_left(&lhs, (unsigned)shift))
            return -2;
    }
    else
    {
        if (!big_shift_left(&rhs, (unsigned)(-shift)))
            return -2;
    }

    return big_compare(&lhs, &rhs);
}

/*
 * All three instantiations compute their *own* significand digits natively.
 * In particular, long double is never converted to double. The bit recovery
 * is exact under radix-two floating-point arithmetic: for frexp's fraction,
 * multiplication by 2 and subtraction of 0 or 1 are exactly representable.
 *
 * Return >=0 iff z is at or above the exact mathematical threshold.
 * Return -2 if a supposedly supported numerical representation could not be
 * represented by the bounded reference integer implementation.
 */
#define DEFINE_NATIVE_COMPARISON(NAME, TYPE, FREXP_FN, NEXTAFTER_FN, SIGNIFICAND_BITS, FORMAT) \
static int NAME##_compare(TYPE z, uint32_t boundary_h_m) \
{ \
    if (!(z >= (TYPE)10'000.0) || !isfinite(z)) \
        return -1; \
    if ((SIGNIFICAND_BITS) > (int)MAX_SIGNIFICAND_BITS) \
        return -2; \
    int exponent = 0; \
    TYPE fraction = FREXP_FN(z, &exponent); \
    big_uint_t significand = {0}; \
    for (int i = 0; i < (SIGNIFICAND_BITS); ++i) \
    { \
        fraction *= (TYPE)2.0; \
        const uint32_t digit = fraction >= (TYPE)1.0 ? 1U : 0U; \
        if (digit != 0U) \
            fraction -= (TYPE)1.0; \
        if (!big_append_bit(&significand, digit)) \
            return -2; \
    } \
    if (fraction != (TYPE)0.0) \
        return -2; \
    return compare_significand_to_boundary(&significand, \
                                           exponent - (SIGNIFICAND_BITS), \
                                           boundary_h_m); \
} \
static int NAME##_layer(TYPE z) \
{ \
    int result = 0; \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        const int cmp = NAME##_compare(z, layer_geopotential_m[i]); \
        if (cmp == -2) \
            return -2; \
        if (cmp < 0) \
            break; \
        ++result; \
    } \
    return result; \
} \
static int NAME##_emit(void) \
{ \
    for (unsigned i = 0U; i < LAYER_COUNT; ++i) \
    { \
        const uint32_t h = layer_geopotential_m[i]; \
        TYPE threshold = ((TYPE)EARTH_RADIUS_M * (TYPE)h) / \
                         (TYPE)(EARTH_RADIUS_M - h); \
        unsigned adjustments = 0U; \
        while (NAME##_compare(threshold, h) < 0) \
        { \
            threshold = NEXTAFTER_FN(threshold, (TYPE)INFINITY); \
            if (++adjustments > MAX_THRESHOLD_ADJUSTMENTS) \
                return 1; \
        } \
        TYPE predecessor = NEXTAFTER_FN(threshold, -(TYPE)INFINITY); \
        while (NAME##_compare(predecessor, h) >= 0) \
        { \
            threshold = predecessor; \
            predecessor = NEXTAFTER_FN(threshold, -(TYPE)INFINITY); \
            if (++adjustments > MAX_THRESHOLD_ADJUSTMENTS) \
                return 1; \
        } \
        printf("THRESHOLD,%s,%" PRIu32 "," FORMAT "," FORMAT "\n", \
               #NAME, h, threshold, predecessor); \
        TYPE values[5] = {0}; \
        values[2] = threshold; \
        values[1] = predecessor; \
        values[0] = NEXTAFTER_FN(predecessor, -(TYPE)INFINITY); \
        values[3] = NEXTAFTER_FN(threshold, (TYPE)INFINITY); \
        values[4] = NEXTAFTER_FN(values[3], (TYPE)INFINITY); \
        for (int j = 0; j < 5; ++j) \
        { \
            const int layer = NAME##_layer(values[j]); \
            if (layer < 0) \
                return 1; \
            printf("CASE,%s,%" PRIu32 ",%d," FORMAT ",%d\n", \
                   #NAME, h, j - 2, values[j], layer); \
        } \
    } \
    return 0; \
}

DEFINE_NATIVE_COMPARISON(float, float, frexpf, nextafterf, FLT_MANT_DIG, "%a")
DEFINE_NATIVE_COMPARISON(double, double, frexp, nextafter, DBL_MANT_DIG, "%a")
DEFINE_NATIVE_COMPARISON(long_double, long double, frexpl, nextafterl, LDBL_MANT_DIG, "%La")

int main(void)
{
    if (FLT_RADIX != 2 || FLT_MANT_DIG > (int)MAX_SIGNIFICAND_BITS ||
        DBL_MANT_DIG > (int)MAX_SIGNIFICAND_BITS ||
        LDBL_MANT_DIG > (int)MAX_SIGNIFICAND_BITS)
    {
        fputs("UNSUPPORTED: binary radix and <=192 significand bits required\n", stderr);
        return EXIT_FAILURE;
    }

    if (fegetround() != FE_TONEAREST)
    {
        fputs("UNSUPPORTED: FE_TONEAREST required by this test profile\n", stderr);
        return EXIT_FAILURE;
    }

    printf("PROFILE,float,%d,%d,%zu,%d,%d,nearest\n",
           FLT_RADIX, FLT_MANT_DIG, sizeof(float), FLT_MIN_EXP, FLT_MAX_EXP);
    printf("PROFILE,double,%d,%d,%zu,%d,%d,nearest\n",
           FLT_RADIX, DBL_MANT_DIG, sizeof(double), DBL_MIN_EXP, DBL_MAX_EXP);
    printf("PROFILE,long_double,%d,%d,%zu,%d,%d,nearest\n",
           FLT_RADIX, LDBL_MANT_DIG, sizeof(long double), LDBL_MIN_EXP,
           LDBL_MAX_EXP);

    if (float_emit() || double_emit() || long_double_emit())
    {
        fputs("FAIL: exact rational comparison or threshold search\n", stderr);
        return EXIT_FAILURE;
    }

    /* A finite, exactly representable cancellation witness for native FMA. */
    volatile float f_a = 1.0f + FLT_EPSILON;
    volatile float f_b = 1.0f - FLT_EPSILON;
    volatile double d_a = 1.0 + DBL_EPSILON;
    volatile double d_b = 1.0 - DBL_EPSILON;
    volatile long double l_a = 1.0L + LDBL_EPSILON;
    volatile long double l_b = 1.0L - LDBL_EPSILON;

    printf("FMA,float,%a\n", (double)fmaf(f_a, f_b, -1.0f));
    printf("FMA,double,%a\n", fma(d_a, d_b, -1.0));
    printf("FMA,long_double,%La\n", fmal(l_a, l_b, -1.0L));

    return EXIT_SUCCESS;
}

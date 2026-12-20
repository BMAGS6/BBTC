/**
 * @file aux_binary128.c
 * @brief Research-only GCC libquadmath 113-significand-bit extension probe.
 *
 * @details This is NOT a test of a C long double binary128 ABI. It uses the
 * GNU __float128 type and matching libquadmath functions. The committed
 * A1-N3 exact bounded-integer reference is reused without modification,
 * while this translation unit independently recovers 113 significand bits.
 *
 * The native input is compared exactly with each USSA76 nominal layer
 * boundary using (R-H)*z >= R*H. No cross-family demotion is permitted.
 * The reported threshold and preceding representable number are checked
 * again by an independent Python Fraction oracle.
 *
 * Research outputs are not production claims, public C23 APIs, compiler ABI
 * certifications, or complete atmospheric thermodynamic evaluations.
 */
#define main bbtc_reference_original_main
#include "../EB5_2_A1_N3_PORTABILITY_REFERENCE_V1/portable_boundaries.c"
#undef main

#include <quadmath.h>
#include <string.h>

#ifndef __SIZEOF_FLOAT128__
#error "GCC __float128 extension is required for this auxiliary experiment"
#endif

#define QUAD_PRECISION_BITS 113
#define QUAD_SAMPLE_COUNT 1024U

typedef __float128 quad_t;

/** @brief Format the exact native quad value in hexadecimal without demotion. */
static bool emit_quad(const char* kind, int index, quad_t value, int layer)
{
    char hex[256] = {0};

    const int length = quadmath_snprintf(hex, sizeof hex, "%Qa", value);

    if (length <= 0 || (size_t)length >= sizeof hex)
        return false;

    printf("%s,%d,%s,%d\n", kind, index, hex, layer);
    return true;
}

/**
 * @brief Compare exactly represented binary128 z against a source boundary.
 * @return -1 below; 0 at; +1 above; -2 for unsupported intermediate state.
 */
static int quad_compare(quad_t z, uint32_t boundary_h_m)
{
    if (!(z >= (quad_t)10'000))
        return -1;

    int exponent = 0;
    quad_t fraction = frexpq(z, &exponent);
    big_uint_t significand = {0};

    for (int i = 0; i < QUAD_PRECISION_BITS; ++i)
    {
        fraction *= (quad_t)2;
        const uint32_t digit = fraction >= (quad_t)1 ? 1U : 0U;

        if (digit != 0U)
            fraction -= (quad_t)1;

        if (!big_append_bit(&significand, digit))
            return -2;
    }

    if (fraction != (quad_t)0)
        return -2;

    return compare_significand_to_boundary(
        &significand, exponent - QUAD_PRECISION_BITS, boundary_h_m);
}

/** @return Layer 0..6, or negative when rejected. */
static int quad_layer(quad_t z)
{
    if (!(z >= (quad_t)0 && z <= (quad_t)86'000))
        return -2;

    int layer = 0;

    for (unsigned i = 0U; i < LAYER_COUNT; ++i)
    {
        const int result = quad_compare(z, layer_geopotential_m[i]);

        if (result == -2)
            return -2;

        if (result < 0)
            break;

        ++layer;
    }

    return layer;
}

/** @brief Find the smallest binary128 representable value >= exact boundary. */
static bool construct_quad_cutoffs(quad_t cutoffs[LAYER_COUNT])
{
    for (unsigned i = 0U; i < LAYER_COUNT; ++i)
    {
        const uint32_t h = layer_geopotential_m[i];
        const quad_t r = (quad_t)EARTH_RADIUS_M;
        quad_t candidate = (r * (quad_t)h) /
                           (quad_t)(EARTH_RADIUS_M - h);
        unsigned adjustments = 0U;
        int cmp = quad_compare(candidate, h);

        if (cmp == -2)
            return false;

        while (cmp < 0)
        {
            candidate = nextafterq(candidate, HUGE_VALQ);
            if (++adjustments > MAX_THRESHOLD_ADJUSTMENTS)
                return false;
            cmp = quad_compare(candidate, h);
            if (cmp == -2)
                return false;
        }

        quad_t previous = nextafterq(candidate, -HUGE_VALQ);
        cmp = quad_compare(previous, h);
        if (cmp == -2)
            return false;

        while (cmp >= 0)
        {
            candidate = previous;
            previous = nextafterq(candidate, -HUGE_VALQ);
            if (++adjustments > MAX_THRESHOLD_ADJUSTMENTS)
                return false;
            cmp = quad_compare(previous, h);
            if (cmp == -2)
                return false;
        }

        if (quad_compare(candidate, h) < 0 ||
            quad_compare(previous, h) != -1 ||
            (i > 0U && candidate <= cutoffs[i - 1U]))
            return false;

        cutoffs[i] = candidate;
    }

    return true;
}

static int quad_fast_layer(quad_t z, const quad_t cutoffs[LAYER_COUNT])
{
    if (!(z >= (quad_t)0 && z <= (quad_t)86'000))
        return -2;

    for (unsigned i = 0U; i < LAYER_COUNT; ++i)
    {
        if (z < cutoffs[i])
            return (int)i;
    }

    return (int)LAYER_COUNT;
}

int main(void)
{
    if (FLT_RADIX != 2 || FLT128_MANT_DIG != QUAD_PRECISION_BITS ||
        sizeof(quad_t) != 16U || fegetround() != FE_TONEAREST)
    {
        fputs("UNSUPPORTED: expected 113-bit binary128 and FE_TONEAREST\n", stderr);
        return EXIT_FAILURE;
    }

    char* end = NULL;
    const quad_t parsed = strtoflt128("1.5", &end);

    if (end == NULL || *end != '\0' || parsed != (quad_t)3 / (quad_t)2)
    {
        fputs("FAIL: native quadmath text conversion\n", stderr);
        return EXIT_FAILURE;
    }

    printf("PROFILE,113,16,nearest,auxiliary___float128_libquadmath\n");

    quad_t cutoffs[LAYER_COUNT] = {0};

    if (!construct_quad_cutoffs(cutoffs))
    {
        fputs("FAIL: exact binary128 cutoff construction\n", stderr);
        return EXIT_FAILURE;
    }

    for (unsigned i = 0U; i < LAYER_COUNT; ++i)
    {
        const uint32_t h = layer_geopotential_m[i];
        const quad_t at = cutoffs[i];
        const quad_t predecessor = nextafterq(at, -HUGE_VALQ);
        char at_hex[256] = {0};
        char before_hex[256] = {0};

        if (quadmath_snprintf(at_hex, sizeof at_hex, "%Qa", at) <= 0 ||
            quadmath_snprintf(before_hex, sizeof before_hex, "%Qa", predecessor) <= 0)
            return EXIT_FAILURE;

        printf("THRESHOLD,%" PRIu32 ",%s,%s\n", h, at_hex, before_hex);

        quad_t cases[5] = {0};
        cases[2] = at;
        cases[1] = predecessor;
        cases[0] = nextafterq(cases[1], -HUGE_VALQ);
        cases[3] = nextafterq(cases[2], HUGE_VALQ);
        cases[4] = nextafterq(cases[3], HUGE_VALQ);

        for (int j = 0; j < 5; ++j)
        {
            const int exact = quad_layer(cases[j]);
            const int fast = quad_fast_layer(cases[j], cutoffs);
            char hex[256] = {0};
            if (exact < 0 || exact != fast ||
                quadmath_snprintf(hex, sizeof hex, "%Qa", cases[j]) <= 0)
                return EXIT_FAILURE;

            printf("NEIGHBOR,%" PRIu32 ",%d,%s,%d\n", h, j - 2, hex, exact);
        }
    }

    uint64_t state = UINT64_C(0x42b7ad9e6c5102d3);
    for (unsigned i = 0U; i < QUAD_SAMPLE_COUNT; ++i)
    {
        state = state * UINT64_C(2'862'933'555'777'941'757) +
                        UINT64_C(3'037'000'493);
        const quad_t z = (quad_t)((state >> 17U) % UINT64_C(86'000'001)) /
                         (quad_t)1'000;
        const int exact = quad_layer(z);
        const int fast = quad_fast_layer(z, cutoffs);

        if (exact < 0 || exact != fast ||
            !emit_quad("SAMPLE", (int)i, z, fast))
            return EXIT_FAILURE;
    }

    const quad_t epsilon = nextafterq((quad_t)1, (quad_t)2) - (quad_t)1;
    volatile quad_t a = (quad_t)1 + epsilon;
    volatile quad_t b = (quad_t)1 - epsilon;
    const quad_t fused = fmaq(a, b, -(quad_t)1);
    char fma_hex[256] = {0};

    if (quadmath_snprintf(fma_hex, sizeof fma_hex, "%Qa", fused) <= 0)
        return EXIT_FAILURE;

    printf("FMA,%s\n", fma_hex);
    puts("STATUS,PASS");
    return EXIT_SUCCESS;
}

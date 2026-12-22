/**
 * @file
 * @brief Private bounded integer arithmetic for exact represented-native A1 cutoffs.
 *
 * @details Adapted as new implementation code from the reviewed A1-N3
 * portability reference. The scientific decision is the integer relation
 * (R - H_b)*z >= R*H_b, with exact represented-native binary z. All big
 * integer operations run at context initialization, NOT on the sampling path.
 * Inputs to this comparator are finite, positive values near 11-72 km.
 */
#ifndef BBTC_USSA76_A1_EXACT_INTERNAL_H
#define BBTC_USSA76_A1_EXACT_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#define A1_EXACT_WORDS 12U
#define A1_EARTH_RADIUS 6'356'766U
#define A1_CUTOFF_COUNT 6U
#define A1_MAX_CUTOFF_ADJUSTMENTS 4'096U

static const uint32_t a1_boundary_h_m[A1_CUTOFF_COUNT] =
{
    11'000u, 20'000u, 32'000u, 47'000u, 51'000u, 71'000u
};

typedef struct a1_big_uint_t
{
    uint32_t word[A1_EXACT_WORDS];
} a1_big_uint_t;

static bool a1_big_append_bit(a1_big_uint_t* value, uint32_t bit)
{
    uint32_t carry = bit;
    for (unsigned i = 0u; i < A1_EXACT_WORDS; ++i)
    {
        const uint32_t next = value->word[i] >> 31;
        value->word[i] = (value->word[i] << 1) | carry;
        carry = next;
    }
    return carry == 0u;
}

static a1_big_uint_t a1_big_from_u64(uint64_t value)
{
    a1_big_uint_t result = {0};
    result.word[0] = (uint32_t)value;
    result.word[1] = (uint32_t)(value >> 32);
    return result;
}

static bool a1_big_multiply_u32(a1_big_uint_t* value, uint32_t factor)
{
    uint64_t carry = 0u;
    for (unsigned i = 0u; i < A1_EXACT_WORDS; ++i)
    {
        const uint64_t product = (uint64_t)value->word[i] * factor + carry;
        value->word[i] = (uint32_t)product;
        carry = product >> 32;
    }
    return carry == 0u;
}

static bool a1_big_shift_left(a1_big_uint_t* value, unsigned count)
{
    for (unsigned i = 0u; i < count; ++i)
        if (!a1_big_append_bit(value, 0u))
            return false;
    return true;
}

static int a1_big_compare(const a1_big_uint_t* lhs, const a1_big_uint_t* rhs)
{
    for (unsigned i = A1_EXACT_WORDS; i-- > 0u;)
    {
        if (lhs->word[i] < rhs->word[i])
            return -1;
        if (lhs->word[i] > rhs->word[i])
            return 1;
    }
    return 0;
}

/* -2 is an internal capacity/ABI failure; otherwise return mathematical sign. */
static int a1_exact_boundary_relation(const a1_big_uint_t* significand,
                                       int binary_shift, uint32_t boundary_h_m)
{
    a1_big_uint_t lhs = *significand;
    a1_big_uint_t rhs = a1_big_from_u64(
        (uint64_t)A1_EARTH_RADIUS * boundary_h_m
    );
    if (!a1_big_multiply_u32(&lhs, A1_EARTH_RADIUS - boundary_h_m))
        return -2;
    if (binary_shift >= 0)
    {
        if (!a1_big_shift_left(&lhs, (unsigned)binary_shift))
            return -2;
    }
    else
    {
        if (!a1_big_shift_left(&rhs, (unsigned)(-binary_shift)))
            return -2;
    }
    return a1_big_compare(&lhs, &rhs);
}

#endif /* BBTC_USSA76_A1_EXACT_INTERNAL_H */

/**
 * @file
 * @brief Per-native-precision direct USSA76 A1/A2 dispatch implementation.
 *
 * @details This INTERNAL C23 implementation template is included once per
 * native floating family. The including translation unit defines the type,
 * result/context names, function suffix, and the two existing evaluators.
 * No new atmosphere physics lives here: the operation is only classification
 * of an already-represented geometric altitude followed by an exact call to
 * one of the preexisting model functions.
 *
 * IMPORTANT: do not include or compile this template independently. No
 * global state, allocation, implicit context initialization, or precision
 * conversion is permitted. A1's physical output semantics and A2's separate
 * neutral-species semantics are deliberately not reconciled in this layer.
 */
#include <bbtc/external_ballistics/ussa76_dispatch.h>

#include <math.h>
#include <stddef.h>

#ifdef __FAST_MATH__
#   error "USSA76 direct dispatcher requires compilation without -ffast-math"
#endif

#define A2D_JOIN_INNER(a, b) a##b
#define A2D_JOIN(a, b) A2D_JOIN_INNER(a, b)
#define A2D_FUNCTION A2D_JOIN(bbtc_eb_ussa76_dispatch_, A2D_SUFFIX)

/**
 * @brief Classify geometric altitude, invoke exactly one source-defined model.
 *
 * @details This function does not inspect the A1 context for upper-altitude
 * queries. A2 is independently usable even with lower_context == NULL. For
 * lower queries, the existing A1 evaluator performs the complete context/
 * ABI/floating-environment checks. A2 performs its own validation otherwise.
 * Any failure leaves the caller's complete output in the NONE/+0 state;
 * a temporary candidate is published only on successful evaluation.
 */
bbtc_status_e A2D_FUNCTION(
    const A2D_CONTEXT* lower_context,
    A2D_TYPE geometric_altitude_m,
    A2D_SAMPLE* out_sample)
{
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_sample = (A2D_SAMPLE){0};

    if (isnan(geometric_altitude_m))
        return BBTC_STATUS_NAN_INPUT;

    if (!isfinite(geometric_altitude_m))
        return BBTC_STATUS_NONFINITE_INPUT;

    if (geometric_altitude_m < A2D_LIT(0.0)
        || geometric_altitude_m > A2D_LIT(1'000'000.0))
    {
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    }

    A2D_SAMPLE candidate = {0};
    bbtc_status_e status;

    /*
     * The split comparison must happen in native arithmetic. In particular,
     * nextafterl(86 km, +inf) remains an A2 value even if it would round to
     * 86 km when mistakenly narrowed to double. The 86 km exact boundary is
     * intentionally owned by A1; no physical blending or gap is introduced.
     */
    if (geometric_altitude_m <= A2D_LIT(86'000.0))
    {
        status = A2D_LOWER_EVALUATE(lower_context, geometric_altitude_m, &candidate.lower);

        if (status != BBTC_STATUS_SUCCESS)
            return status;

        candidate.region = BBTC_EB_USSA76_REGION_LOWER;
    }
    else
    {
        status = A2D_UPPER_EVALUATE(geometric_altitude_m, &candidate.upper);

        if (status != BBTC_STATUS_SUCCESS)
            return status;

        candidate.region = BBTC_EB_USSA76_REGION_UPPER;
    }

    *out_sample = candidate;
    return BBTC_STATUS_SUCCESS;
}

#undef A2D_FUNCTION
#undef A2D_JOIN
#undef A2D_JOIN_INNER

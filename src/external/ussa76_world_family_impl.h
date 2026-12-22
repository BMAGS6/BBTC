/**
 * @file
 * @brief Private native-family implementation of local USSA76 world projection.
 *
 * @details This C23 implementation template is included exactly once by each
 * native-precision translation unit. Including units define A2W_TYPE,
 * A2W_SUFFIX, A2W_MAPPING, A2W_VECTOR, A2W_SAMPLE, A2W_ABS, A2W_EPSILON,
 * A2W_LIT, A2W_VALIDATE_REQUEST, and A2W_DISPATCH. No public ABI is
 * introduced by this header. Never compile or include it independently.
 *
 * Only geometry and validation appear here. The atmospheric result is
 * delegated unchanged to A2-P4a, preserving explicit region tagging and
 * availability bits. This has no dependence on local axis naming, Earth
 * curvature, location/time weather, or game-specific physics.
 */
#include <bbtc/external_ballistics/ussa76_world.h>

#include "environment_request_validation_internal.h"

#include <fenv.h>
#include <math.h>
#include <stddef.h>

#ifdef __FAST_MATH__
#   error "USSA76 world adapter requires compilation without -ffast-math"
#endif

#define A2W_JOIN2(a, b) a##b
#define A2W_JOIN(a, b) A2W_JOIN2(a, b)
#define A2W_FUNCTION A2W_JOIN(bbtc_eb_ussa76_world_evaluate_, A2W_SUFFIX)

/**
 * @brief Validate an immutable mapping and evaluate at one native world point.
 *
 * @details This matches A1-P2's scan and arithmetic ordering and calls the
 * shared EB5.1 position/time validator rather than copying its rules.
 * Error handling is transactional: the caller's output is set to the empty
 * result at entry, the dispatcher fills a separate stack candidate, and the
 * result is published only on success. No partial A1/A2 state can leak.
 *
 * The up-vector squared norm is tested, not the norm itself, to avoid a
 * sqrt and stay consistent with A1-P2. A deviation by at most 16 machine
 * epsilons is accepted as representational roundoff, not as permission for
 * deliberately scaled axes. Axis selection is entirely caller-defined.
 */
bbtc_status_e A2W_FUNCTION(
    const A2W_MAPPING* mapping,
    const A2W_VECTOR* position_world_m,
    A2W_TYPE time_s,
    A2W_SAMPLE* out_sample)
{
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_sample = (A2W_SAMPLE){0};

    if (mapping == NULL || position_world_m == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    const bbtc_status_e request_status = A2W_VALIDATE_REQUEST(position_world_m, time_s);
    if (request_status != BBTC_STATUS_SUCCESS)
        return request_status;

    /* First classify every NaN, then every infinity. Scanning in two passes
     * is intentional: NaN has precedence over an infinity in another field. */
    const A2W_TYPE fields[] =
    {
        mapping->origin_world_m.x,
        mapping->origin_world_m.y,
        mapping->origin_world_m.z,
        mapping->up_world_unit.x,
        mapping->up_world_unit.y,
        mapping->up_world_unit.z,
        mapping->origin_geometric_altitude_m
    };

    for (size_t i = 0u; i < sizeof(fields) / sizeof(fields[0]); ++i)
        if (isnan(fields[i]))
            return BBTC_STATUS_NAN_INPUT;

    for (size_t i = 0u; i < sizeof(fields) / sizeof(fields[0]); ++i)
        if (isinf(fields[i]))
            return BBTC_STATUS_NONFINITE_INPUT;

    if (fegetround() != FE_TONEAREST)
        return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

    const A2W_TYPE norm_squared =
          mapping->up_world_unit.x * mapping->up_world_unit.x
        + mapping->up_world_unit.y * mapping->up_world_unit.y
        + mapping->up_world_unit.z * mapping->up_world_unit.z;

    if (!isfinite(norm_squared)
        || A2W_ABS(norm_squared - A2W_LIT(1.0))
           > A2W_LIT(16.0) * A2W_EPSILON)
    {
        return BBTC_STATUS_INCONSISTENT_CONFIGURATION;
    }

    /**
     * @par Local geometric-altitude evaluation
     * The components are computed in native precision. Each operation is
     * checked for finite results, so a subtraction that overflows is not
     * misclassified as an altitude outside the model's domain. The exact
     * association of the dot product matches the historical A1 adapter.
     */
    const A2W_TYPE dx = position_world_m->x - mapping->origin_world_m.x;
    const A2W_TYPE dy = position_world_m->y - mapping->origin_world_m.y;
    const A2W_TYPE dz = position_world_m->z - mapping->origin_world_m.z;
    if (!isfinite(dx) || !isfinite(dy) || !isfinite(dz))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const A2W_TYPE px = dx * mapping->up_world_unit.x;
    const A2W_TYPE py = dy * mapping->up_world_unit.y;
    const A2W_TYPE pz = dz * mapping->up_world_unit.z;
    if (!isfinite(px) || !isfinite(py) || !isfinite(pz))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const A2W_TYPE projection = (px + py) + pz;
    if (!isfinite(projection))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const A2W_TYPE altitude_m = mapping->origin_geometric_altitude_m + projection;
    if (!isfinite(altitude_m))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    /* Only this call selects the atmosphere region. Lower context is checked
     * by A2-P4a solely for its A1 branch; A2 remains fully independent. */
    A2W_SAMPLE candidate = {0};
    const bbtc_status_e status = A2W_DISPATCH(
        mapping->lower_context, altitude_m, &candidate
    );
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    *out_sample = candidate;
    return BBTC_STATUS_SUCCESS;
}

#undef A2W_FUNCTION
#undef A2W_JOIN
#undef A2W_JOIN2

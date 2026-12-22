/**
 * @file
 * @brief Native A1 world-position callback adapters for EB5.1 providers.
 *
 * @details Each family computes a caller-defined local flat-height projection
 * in its own precision, then delegates the atmosphere law to its existing A1
 * evaluator. The request validator is shared with the sealed EB5.1 dispatch
 * path. No geometry datum, weather, wind, allocation or mutable global state
 * is introduced. Keep the three functions explicit for source review.
 */
#include <bbtc/external_ballistics/ussa76_a1_provider.h>

#include "environment_request_validation_internal.h"

#include <fenv.h>
#include <float.h>
#include <math.h>
#include <stddef.h>

#ifdef __FAST_MATH__
#   error "USSA76 A1 provider requires compilation without -ffast-math"
#endif

/**
 * @brief Validate and map one float EB5.1 request into the A1 domain.
 *
 * Invalid positions and times follow the existing dispatcher precedence.
 * The mapping's own values are then scanned for NaN before infinity. The
 * squared-length check rejects an invalid up direction without normalizing
 * it; the exact A1 evaluator retains authority over its model and domain.
 */
bbtc_status_e bbtc_eb_ussa76_a1_provider_sample_float(
    const void* context,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_atmosphere_sample_float_t* out_sample
)
{
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_sample = (bbtc_eb_atmosphere_sample_float_t){0};

    if (context == NULL || position_world_m == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    const bbtc_eb_ussa76_a1_provider_float_t* mapping = context;
    if (mapping->model == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    const bbtc_status_e request_status = bbtc_eb_environment_request_validate_float(
        position_world_m, time_s
    );
    if (request_status != BBTC_STATUS_SUCCESS)
        return request_status;

    const float mapping_values[] =
    {
        mapping->origin_world_m.x, mapping->origin_world_m.y, mapping->origin_world_m.z,
        mapping->up_world_unit.x, mapping->up_world_unit.y, mapping->up_world_unit.z,
        mapping->origin_geometric_altitude_m
    };

    for (size_t i = 0u; i < sizeof(mapping_values) / sizeof(mapping_values[0]); ++i)
        if (isnan(mapping_values[i]))
            return BBTC_STATUS_NAN_INPUT;

    for (size_t i = 0u; i < sizeof(mapping_values) / sizeof(mapping_values[0]); ++i)
        if (isinf(mapping_values[i]))
            return BBTC_STATUS_NONFINITE_INPUT;

    /* Mapping arithmetic must use the same nearest-rounding profile as A1. */
    if (fegetround() != FE_TONEAREST)
        return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

    const float up_squared = mapping->up_world_unit.x * mapping->up_world_unit.x
        + mapping->up_world_unit.y * mapping->up_world_unit.y
        + mapping->up_world_unit.z * mapping->up_world_unit.z;

    if (!isfinite(up_squared)
        || fabsf(up_squared - 1.0f) > 16.0f * FLT_EPSILON)
    {
        return BBTC_STATUS_INCONSISTENT_CONFIGURATION;
    }

    /* Check every intermediate to distinguish finite out-of-domain altitude
     * from arithmetic overflow in a caller's world-coordinate frame. */
    const float dx = position_world_m->x - mapping->origin_world_m.x;
    const float dy = position_world_m->y - mapping->origin_world_m.y;
    const float dz = position_world_m->z - mapping->origin_world_m.z;
    if (!isfinite(dx) || !isfinite(dy) || !isfinite(dz))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const float projected_x = dx * mapping->up_world_unit.x;
    const float projected_y = dy * mapping->up_world_unit.y;
    const float projected_z = dz * mapping->up_world_unit.z;
    if (!isfinite(projected_x) || !isfinite(projected_y) || !isfinite(projected_z))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const float projected = (projected_x + projected_y) + projected_z;
    if (!isfinite(projected))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const float altitude = mapping->origin_geometric_altitude_m + projected;
    if (!isfinite(altitude))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    return bbtc_eb_ussa76_a1_evaluate_float(mapping->model, altitude, out_sample);
}

/**
 * @brief Validate and map one double EB5.1 request into the A1 domain.
 *
 * Invalid positions and times follow the existing dispatcher precedence.
 * The mapping's own values are then scanned for NaN before infinity. The
 * squared-length check rejects an invalid up direction without normalizing
 * it; the exact A1 evaluator retains authority over its model and domain.
 */
bbtc_status_e bbtc_eb_ussa76_a1_provider_sample_double(
    const void* context,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_atmosphere_sample_double_t* out_sample
)
{
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_sample = (bbtc_eb_atmosphere_sample_double_t){0};

    if (context == NULL || position_world_m == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    const bbtc_eb_ussa76_a1_provider_double_t* mapping = context;
    if (mapping->model == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    const bbtc_status_e request_status = bbtc_eb_environment_request_validate_double(
        position_world_m, time_s
    );
    if (request_status != BBTC_STATUS_SUCCESS)
        return request_status;

    const double mapping_values[] =
    {
        mapping->origin_world_m.x, mapping->origin_world_m.y, mapping->origin_world_m.z,
        mapping->up_world_unit.x, mapping->up_world_unit.y, mapping->up_world_unit.z,
        mapping->origin_geometric_altitude_m
    };

    for (size_t i = 0u; i < sizeof(mapping_values) / sizeof(mapping_values[0]); ++i)
        if (isnan(mapping_values[i]))
            return BBTC_STATUS_NAN_INPUT;

    for (size_t i = 0u; i < sizeof(mapping_values) / sizeof(mapping_values[0]); ++i)
        if (isinf(mapping_values[i]))
            return BBTC_STATUS_NONFINITE_INPUT;

    /* Mapping arithmetic must use the same nearest-rounding profile as A1. */
    if (fegetround() != FE_TONEAREST)
        return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

    const double up_squared = mapping->up_world_unit.x * mapping->up_world_unit.x
        + mapping->up_world_unit.y * mapping->up_world_unit.y
        + mapping->up_world_unit.z * mapping->up_world_unit.z;

    if (!isfinite(up_squared)
        || fabs(up_squared - 1.0) > 16.0 * DBL_EPSILON)
    {
        return BBTC_STATUS_INCONSISTENT_CONFIGURATION;
    }

    /* Check every intermediate to distinguish finite out-of-domain altitude
     * from arithmetic overflow in a caller's world-coordinate frame. */
    const double dx = position_world_m->x - mapping->origin_world_m.x;
    const double dy = position_world_m->y - mapping->origin_world_m.y;
    const double dz = position_world_m->z - mapping->origin_world_m.z;
    if (!isfinite(dx) || !isfinite(dy) || !isfinite(dz))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const double projected_x = dx * mapping->up_world_unit.x;
    const double projected_y = dy * mapping->up_world_unit.y;
    const double projected_z = dz * mapping->up_world_unit.z;
    if (!isfinite(projected_x) || !isfinite(projected_y) || !isfinite(projected_z))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const double projected = (projected_x + projected_y) + projected_z;
    if (!isfinite(projected))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const double altitude = mapping->origin_geometric_altitude_m + projected;
    if (!isfinite(altitude))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    return bbtc_eb_ussa76_a1_evaluate_double(mapping->model, altitude, out_sample);
}

/**
 * @brief Validate and map one long double EB5.1 request into the A1 domain.
 *
 * Invalid positions and times follow the existing dispatcher precedence.
 * The mapping's own values are then scanned for NaN before infinity. The
 * squared-length check rejects an invalid up direction without normalizing
 * it; the exact A1 evaluator retains authority over its model and domain.
 */
bbtc_status_e bbtc_eb_ussa76_a1_provider_sample_long_double(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_atmosphere_sample_long_double_t* out_sample
)
{
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_sample = (bbtc_eb_atmosphere_sample_long_double_t){0};

    if (context == NULL || position_world_m == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    const bbtc_eb_ussa76_a1_provider_long_double_t* mapping = context;
    if (mapping->model == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    const bbtc_status_e request_status = bbtc_eb_environment_request_validate_long_double(
        position_world_m, time_s
    );
    if (request_status != BBTC_STATUS_SUCCESS)
        return request_status;

    const long double mapping_values[] =
    {
        mapping->origin_world_m.x, mapping->origin_world_m.y, mapping->origin_world_m.z,
        mapping->up_world_unit.x, mapping->up_world_unit.y, mapping->up_world_unit.z,
        mapping->origin_geometric_altitude_m
    };

    for (size_t i = 0u; i < sizeof(mapping_values) / sizeof(mapping_values[0]); ++i)
        if (isnan(mapping_values[i]))
            return BBTC_STATUS_NAN_INPUT;

    for (size_t i = 0u; i < sizeof(mapping_values) / sizeof(mapping_values[0]); ++i)
        if (isinf(mapping_values[i]))
            return BBTC_STATUS_NONFINITE_INPUT;

    /* Mapping arithmetic must use the same nearest-rounding profile as A1. */
    if (fegetround() != FE_TONEAREST)
        return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;

    const long double up_squared = mapping->up_world_unit.x * mapping->up_world_unit.x
        + mapping->up_world_unit.y * mapping->up_world_unit.y
        + mapping->up_world_unit.z * mapping->up_world_unit.z;

    if (!isfinite(up_squared)
        || fabsl(up_squared - 1.0L) > 16.0L * LDBL_EPSILON)
    {
        return BBTC_STATUS_INCONSISTENT_CONFIGURATION;
    }

    /* Check every intermediate to distinguish finite out-of-domain altitude
     * from arithmetic overflow in a caller's world-coordinate frame. */
    const long double dx = position_world_m->x - mapping->origin_world_m.x;
    const long double dy = position_world_m->y - mapping->origin_world_m.y;
    const long double dz = position_world_m->z - mapping->origin_world_m.z;
    if (!isfinite(dx) || !isfinite(dy) || !isfinite(dz))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const long double projected_x = dx * mapping->up_world_unit.x;
    const long double projected_y = dy * mapping->up_world_unit.y;
    const long double projected_z = dz * mapping->up_world_unit.z;
    if (!isfinite(projected_x) || !isfinite(projected_y) || !isfinite(projected_z))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const long double projected = (projected_x + projected_y) + projected_z;
    if (!isfinite(projected))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    const long double altitude = mapping->origin_geometric_altitude_m + projected;
    if (!isfinite(altitude))
        return BBTC_STATUS_NUMERICAL_FAILURE;

    return bbtc_eb_ussa76_a1_evaluate_long_double(mapping->model, altitude, out_sample);
}

/**
 * @file
 * @brief Internal request validation shared by the EB5.1 provider adapters.
 *
 * These helpers validate a position/time request, not atmospheric physics.
 * All coordinates are signed metres in the active reference frame; simulation
 * time is nonnegative seconds. A non-null position is a caller precondition.
 *
 * The complete request is scanned for NaN before infinity. This deliberately
 * preserves B5's public precedence even when the offending values occur in
 * different fields. Keeping these pure functions in one private header prevents
 * the atmosphere, wind, and composition boundaries from drifting apart.
 *
 * Nothing here is installed or exported as public BBTC API.
 */
#ifndef BBTC_EB_ENVIRONMENT_REQUEST_VALIDATION_INTERNAL_H
#define BBTC_EB_ENVIRONMENT_REQUEST_VALIDATION_INTERNAL_H

#include <bbtc/external_ballistics/vector.h>
#include <bbtc/status.h>

#include <math.h>
#include <stddef.h>

/**
 * @brief Validate one native-float finite position/time request.
 * @pre position_world_m is not null (checked by the public caller).
 */
static inline bbtc_status_e
bbtc_eb_environment_request_validate_float(
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s
)
{
    const float values[] =
    {
        position_world_m->x,
        position_world_m->y,
        position_world_m->z,
        time_s
    };

    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    {
        if (isnan(values[i]))
        {
            return BBTC_STATUS_NAN_INPUT;
        }
    }

    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    {
        if (isinf(values[i]))
        {
            return BBTC_STATUS_NONFINITE_INPUT;
        }
    }

    if (time_s < (float)0)
    {
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    }

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Validate one native-double finite position/time request.
 * @pre position_world_m is not null (checked by the public caller).
 */
static inline bbtc_status_e
bbtc_eb_environment_request_validate_double(
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s
)
{
    const double values[] =
    {
        position_world_m->x,
        position_world_m->y,
        position_world_m->z,
        time_s
    };

    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    {
        if (isnan(values[i]))
        {
            return BBTC_STATUS_NAN_INPUT;
        }
    }

    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    {
        if (isinf(values[i]))
        {
            return BBTC_STATUS_NONFINITE_INPUT;
        }
    }

    if (time_s < (double)0)
    {
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    }

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Validate one native-long-double finite position/time request.
 * @pre position_world_m is not null (checked by the public caller).
 */
static inline bbtc_status_e
bbtc_eb_environment_request_validate_long_double(
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s
)
{
    const long double values[] =
    {
        position_world_m->x,
        position_world_m->y,
        position_world_m->z,
        time_s
    };

    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    {
        if (isnan(values[i]))
        {
            return BBTC_STATUS_NAN_INPUT;
        }
    }

    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    {
        if (isinf(values[i]))
        {
            return BBTC_STATUS_NONFINITE_INPUT;
        }
    }

    if (time_s < (long double)0)
    {
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    }

    return BBTC_STATUS_SUCCESS;
}

#endif /* BBTC_EB_ENVIRONMENT_REQUEST_VALIDATION_INTERNAL_H */

/**
 * @file
 * @brief Borrowed EB5.1 wind-provider dispatch.
 *
 * The callback supplies atmospheric-medium velocity in metres per second,
 * not projectile-relative flow. Negative velocity components are valid.
 *
 * Like sealed B5, each precision-specific dispatcher validates request data,
 * invokes the callback once, and publishes an exact-zero vector on any failure.
 * There are no hidden speed limits, preferred world axes, or wind equations.
 */

#include <bbtc/external_ballistics/wind_provider.h>

#include "environment_request_validation_internal.h"

#include <math.h>
#include <stddef.h>

/**
 * @brief Validate a complete native-float wind result.
 *
 * Deliberately scan every component for NaN before checking for infinity.
 * This function never changes the callback-owned output storage.
 */
static bbtc_status_e
bbtc_eb_wind_sample_validate_float(const bbtc_eb_vec3_float_t* air_velocity)
{
    const float values[] =
    {
        air_velocity->x,
        air_velocity->y,
        air_velocity->z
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

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Dispatch one native-float local-wind request.
 *
 * The result is cleared before invoking a valid callback and again after
 * any callback or complete-vector validation failure.
 */
bbtc_status_e
bbtc_eb_wind_provider_sample_float(
    const bbtc_eb_wind_provider_float_t* provider,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_vec3_float_t* out_air_velocity_world_m_per_s
)
{
    if (out_air_velocity_world_m_per_s == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_float_t){0};

    if (provider == NULL || provider->sample == NULL || position_world_m == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    const bbtc_status_e request_status = bbtc_eb_environment_request_validate_float(
        position_world_m,
        time_s
    );

    if (request_status != BBTC_STATUS_SUCCESS)
    {
        return request_status;
    }

    const bbtc_status_e callback_status = provider->sample(
        provider->context,
        position_world_m,
        time_s,
        out_air_velocity_world_m_per_s
    );

    if (callback_status != BBTC_STATUS_SUCCESS)
    {
        *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_float_t){0};
        return callback_status;
    }

    const bbtc_status_e sample_status = bbtc_eb_wind_sample_validate_float(
        out_air_velocity_world_m_per_s
    );

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_float_t){0};
        return sample_status;
    }

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Validate a complete native-double wind result.
 *
 * Deliberately scan every component for NaN before checking for infinity.
 * This function never changes the callback-owned output storage.
 */
static bbtc_status_e
bbtc_eb_wind_sample_validate_double(const bbtc_eb_vec3_double_t* air_velocity)
{
    const double values[] =
    {
        air_velocity->x,
        air_velocity->y,
        air_velocity->z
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

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Dispatch one native-double local-wind request.
 *
 * The result is cleared before invoking a valid callback and again after
 * any callback or complete-vector validation failure.
 */
bbtc_status_e
bbtc_eb_wind_provider_sample_double(
    const bbtc_eb_wind_provider_double_t* provider,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_vec3_double_t* out_air_velocity_world_m_per_s
)
{
    if (out_air_velocity_world_m_per_s == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_double_t){0};

    if (provider == NULL || provider->sample == NULL || position_world_m == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    const bbtc_status_e request_status = bbtc_eb_environment_request_validate_double(
        position_world_m,
        time_s
    );

    if (request_status != BBTC_STATUS_SUCCESS)
    {
        return request_status;
    }

    const bbtc_status_e callback_status = provider->sample(
        provider->context,
        position_world_m,
        time_s,
        out_air_velocity_world_m_per_s
    );

    if (callback_status != BBTC_STATUS_SUCCESS)
    {
        *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_double_t){0};
        return callback_status;
    }

    const bbtc_status_e sample_status = bbtc_eb_wind_sample_validate_double(
        out_air_velocity_world_m_per_s
    );

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_double_t){0};
        return sample_status;
    }

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Validate a complete native-long-double wind result.
 *
 * Deliberately scan every component for NaN before checking for infinity.
 * This function never changes the callback-owned output storage.
 */
static bbtc_status_e
bbtc_eb_wind_sample_validate_long_double(const bbtc_eb_vec3_long_double_t* air_velocity)
{
    const long double values[] =
    {
        air_velocity->x,
        air_velocity->y,
        air_velocity->z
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

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Dispatch one native-long-double local-wind request.
 *
 * The result is cleared before invoking a valid callback and again after
 * any callback or complete-vector validation failure.
 */
bbtc_status_e
bbtc_eb_wind_provider_sample_long_double(
    const bbtc_eb_wind_provider_long_double_t* provider,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_vec3_long_double_t* out_air_velocity_world_m_per_s
)
{
    if (out_air_velocity_world_m_per_s == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_long_double_t){0};

    if (provider == NULL || provider->sample == NULL || position_world_m == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    const bbtc_status_e request_status = bbtc_eb_environment_request_validate_long_double(
        position_world_m,
        time_s
    );

    if (request_status != BBTC_STATUS_SUCCESS)
    {
        return request_status;
    }

    const bbtc_status_e callback_status = provider->sample(
        provider->context,
        position_world_m,
        time_s,
        out_air_velocity_world_m_per_s
    );

    if (callback_status != BBTC_STATUS_SUCCESS)
    {
        *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_long_double_t){0};
        return callback_status;
    }

    const bbtc_status_e sample_status = bbtc_eb_wind_sample_validate_long_double(
        out_air_velocity_world_m_per_s
    );

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        *out_air_velocity_world_m_per_s = (bbtc_eb_vec3_long_double_t){0};
        return sample_status;
    }

    return BBTC_STATUS_SUCCESS;
}

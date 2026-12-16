/**
 * @file
 * @brief Borrowed EB5.1 atmosphere-provider dispatch.
 *
 * This module validates the sampling request, calls an application- or
 * BBTC-owned atmosphere exactly once, and checks the returned B4-compatible
 * thermodynamic sample. It deliberately contains no atmosphere equations.
 *
 * A non-null output is cleared before any callback and again after any
 * callback or validation failure; partially populated data never escapes.
 * Each precision family is written explicitly to keep control flow visible
 * and avoid implicit conversion through double.
 */

#include <bbtc/external_ballistics/atmosphere_provider.h>

#include "environment_request_validation_internal.h"

#include <stddef.h>

/**
 * @brief Dispatch one native-float atmosphere sample.
 *
 * Structural errors precede numeric errors. The callback sees an all-zero
 * destination; a failed callback's status is propagated unchanged.
 */
bbtc_status_e
bbtc_eb_atmosphere_provider_sample_float(
    const bbtc_eb_atmosphere_provider_float_t* provider,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_atmosphere_sample_float_t* out_sample
)
{
    if (out_sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_sample = (bbtc_eb_atmosphere_sample_float_t){0};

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
        out_sample
    );

    if (callback_status != BBTC_STATUS_SUCCESS)
    {
        *out_sample = (bbtc_eb_atmosphere_sample_float_t){0};
        return callback_status;
    }

    const bbtc_status_e sample_status = bbtc_eb_atmosphere_sample_validate_float(out_sample);

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        *out_sample = (bbtc_eb_atmosphere_sample_float_t){0};
        return sample_status;
    }

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Dispatch one native-double atmosphere sample.
 *
 * Structural errors precede numeric errors. The callback sees an all-zero
 * destination; a failed callback's status is propagated unchanged.
 */
bbtc_status_e
bbtc_eb_atmosphere_provider_sample_double(
    const bbtc_eb_atmosphere_provider_double_t* provider,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_atmosphere_sample_double_t* out_sample
)
{
    if (out_sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_sample = (bbtc_eb_atmosphere_sample_double_t){0};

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
        out_sample
    );

    if (callback_status != BBTC_STATUS_SUCCESS)
    {
        *out_sample = (bbtc_eb_atmosphere_sample_double_t){0};
        return callback_status;
    }

    const bbtc_status_e sample_status = bbtc_eb_atmosphere_sample_validate_double(out_sample);

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        *out_sample = (bbtc_eb_atmosphere_sample_double_t){0};
        return sample_status;
    }

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Dispatch one native-long-double atmosphere sample.
 *
 * Structural errors precede numeric errors. The callback sees an all-zero
 * destination; a failed callback's status is propagated unchanged.
 */
bbtc_status_e
bbtc_eb_atmosphere_provider_sample_long_double(
    const bbtc_eb_atmosphere_provider_long_double_t* provider,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_atmosphere_sample_long_double_t* out_sample
)
{
    if (out_sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_sample = (bbtc_eb_atmosphere_sample_long_double_t){0};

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
        out_sample
    );

    if (callback_status != BBTC_STATUS_SUCCESS)
    {
        *out_sample = (bbtc_eb_atmosphere_sample_long_double_t){0};
        return callback_status;
    }

    const bbtc_status_e sample_status = bbtc_eb_atmosphere_sample_validate_long_double(out_sample);

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        *out_sample = (bbtc_eb_atmosphere_sample_long_double_t){0};
        return sample_status;
    }

    return BBTC_STATUS_SUCCESS;
}

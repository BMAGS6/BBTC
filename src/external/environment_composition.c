/**
 * @file
 * @brief Compose atmosphere and wind into the sealed B4 environment record.
 *
 * The public B4/B5 interfaces are unchanged. The composition is a borrowed,
 * allocation-free adapter; both callbacks receive the same finite position and
 * time, in that order: atmosphere first, wind second (including in vacuum).
 *
 * Transactional publication means only a complete, validated B4 sample is
 * copied to caller storage. It does not imply atomic CPU memory operations or
 * synchronize mutable callback context across threads.
 */

#include <bbtc/external_ballistics/environment_composition.h>

#include "environment_request_validation_internal.h"

#include <stddef.h>

/**
 * @brief Compose one native-float atmosphere/wind request.
 *
 * Invalid descriptors fail without invoking either callback. A failure of
 * atmosphere suppresses wind. The output stays zero until both providers and
 * the resulting B4 record have validated successfully.
 */
bbtc_status_e
bbtc_eb_environment_composition_evaluate_float(
    const bbtc_eb_environment_composition_float_t* composition,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_environment_sample_float_t* out_sample
)
{
    if (out_sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_sample = (bbtc_eb_environment_sample_float_t){0};

    if (composition == NULL
        || composition->atmosphere.sample == NULL
        || composition->wind.sample == NULL
        || position_world_m == NULL)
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

    /* Stage one: thermodynamics. Never sample wind after atmosphere failure. */
    bbtc_eb_atmosphere_sample_float_t atmosphere = {0};

    const bbtc_status_e atmosphere_status = bbtc_eb_atmosphere_provider_sample_float(
        &composition->atmosphere,
        position_world_m,
        time_s,
        &atmosphere
    );

    if (atmosphere_status != BBTC_STATUS_SUCCESS)
    {
        return atmosphere_status;
    }

    /* Stage two: local air velocity, even for zero-density atmospheres. */
    bbtc_eb_vec3_float_t air_velocity = {0};

    const bbtc_status_e wind_status = bbtc_eb_wind_provider_sample_float(
        &composition->wind,
        position_world_m,
        time_s,
        &air_velocity
    );

    if (wind_status != BBTC_STATUS_SUCCESS)
    {
        return wind_status;
    }

    /* Publish only after the completed local B4 sample validates. */
    const bbtc_eb_environment_sample_float_t complete_sample =
    {
        .air_velocity_world_m_per_s = air_velocity,
        .temperature_k = atmosphere.temperature_k,
        .absolute_pressure_pa = atmosphere.absolute_pressure_pa,
        .air_density_kg_per_m3 = atmosphere.air_density_kg_per_m3,
        .speed_of_sound_m_per_s = atmosphere.speed_of_sound_m_per_s
    };

    const bbtc_status_e sample_status = bbtc_eb_environment_sample_validate_float(
        &complete_sample
    );

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        return sample_status;
    }

    *out_sample = complete_sample;
    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief B5 callback trampoline with the original borrowed composition context.
 *
 * The cast is safe because bind_float stores exactly a pointer to a
 * bbtc_eb_environment_composition_float_t in the B5 descriptor.
 */
static bbtc_status_e
bbtc_eb_environment_composition_b5_callback_float(
    const void* context,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_environment_sample_float_t* out_sample
)
{
    return bbtc_eb_environment_composition_evaluate_float(
        (const bbtc_eb_environment_composition_float_t*)context,
        position_world_m,
        time_s,
        out_sample
    );
}

/**
 * @brief Bind a validated native-float composition as a B5 provider.
 *
 * Binding performs no sampling and takes no ownership. The composition and
 * both nested callback contexts must outlive use of the returned descriptor.
 */
bbtc_status_e
bbtc_eb_environment_composition_bind_float(
    const bbtc_eb_environment_composition_float_t* composition,
    bbtc_eb_environment_provider_float_t* out_provider
)
{
    if (out_provider == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_provider = (bbtc_eb_environment_provider_float_t){0};

    if (composition == NULL
        || composition->atmosphere.sample == NULL
        || composition->wind.sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_provider = (bbtc_eb_environment_provider_float_t)
    {
        .sample = bbtc_eb_environment_composition_b5_callback_float,
        .context = composition
    };

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Compose one native-double atmosphere/wind request.
 *
 * Invalid descriptors fail without invoking either callback. A failure of
 * atmosphere suppresses wind. The output stays zero until both providers and
 * the resulting B4 record have validated successfully.
 */
bbtc_status_e
bbtc_eb_environment_composition_evaluate_double(
    const bbtc_eb_environment_composition_double_t* composition,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_environment_sample_double_t* out_sample
)
{
    if (out_sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_sample = (bbtc_eb_environment_sample_double_t){0};

    if (composition == NULL
        || composition->atmosphere.sample == NULL
        || composition->wind.sample == NULL
        || position_world_m == NULL)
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

    /* Stage one: thermodynamics. Never sample wind after atmosphere failure. */
    bbtc_eb_atmosphere_sample_double_t atmosphere = {0};

    const bbtc_status_e atmosphere_status = bbtc_eb_atmosphere_provider_sample_double(
        &composition->atmosphere,
        position_world_m,
        time_s,
        &atmosphere
    );

    if (atmosphere_status != BBTC_STATUS_SUCCESS)
    {
        return atmosphere_status;
    }

    /* Stage two: local air velocity, even for zero-density atmospheres. */
    bbtc_eb_vec3_double_t air_velocity = {0};

    const bbtc_status_e wind_status = bbtc_eb_wind_provider_sample_double(
        &composition->wind,
        position_world_m,
        time_s,
        &air_velocity
    );

    if (wind_status != BBTC_STATUS_SUCCESS)
    {
        return wind_status;
    }

    /* Publish only after the completed local B4 sample validates. */
    const bbtc_eb_environment_sample_double_t complete_sample =
    {
        .air_velocity_world_m_per_s = air_velocity,
        .temperature_k = atmosphere.temperature_k,
        .absolute_pressure_pa = atmosphere.absolute_pressure_pa,
        .air_density_kg_per_m3 = atmosphere.air_density_kg_per_m3,
        .speed_of_sound_m_per_s = atmosphere.speed_of_sound_m_per_s
    };

    const bbtc_status_e sample_status = bbtc_eb_environment_sample_validate_double(
        &complete_sample
    );

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        return sample_status;
    }

    *out_sample = complete_sample;
    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief B5 callback trampoline with the original borrowed composition context.
 *
 * The cast is safe because bind_double stores exactly a pointer to a
 * bbtc_eb_environment_composition_double_t in the B5 descriptor.
 */
static bbtc_status_e
bbtc_eb_environment_composition_b5_callback_double(
    const void* context,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_environment_sample_double_t* out_sample
)
{
    return bbtc_eb_environment_composition_evaluate_double(
        (const bbtc_eb_environment_composition_double_t*)context,
        position_world_m,
        time_s,
        out_sample
    );
}

/**
 * @brief Bind a validated native-double composition as a B5 provider.
 *
 * Binding performs no sampling and takes no ownership. The composition and
 * both nested callback contexts must outlive use of the returned descriptor.
 */
bbtc_status_e
bbtc_eb_environment_composition_bind_double(
    const bbtc_eb_environment_composition_double_t* composition,
    bbtc_eb_environment_provider_double_t* out_provider
)
{
    if (out_provider == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_provider = (bbtc_eb_environment_provider_double_t){0};

    if (composition == NULL
        || composition->atmosphere.sample == NULL
        || composition->wind.sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_provider = (bbtc_eb_environment_provider_double_t)
    {
        .sample = bbtc_eb_environment_composition_b5_callback_double,
        .context = composition
    };

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Compose one native-long-double atmosphere/wind request.
 *
 * Invalid descriptors fail without invoking either callback. A failure of
 * atmosphere suppresses wind. The output stays zero until both providers and
 * the resulting B4 record have validated successfully.
 */
bbtc_status_e
bbtc_eb_environment_composition_evaluate_long_double(
    const bbtc_eb_environment_composition_long_double_t* composition,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_environment_sample_long_double_t* out_sample
)
{
    if (out_sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_sample = (bbtc_eb_environment_sample_long_double_t){0};

    if (composition == NULL
        || composition->atmosphere.sample == NULL
        || composition->wind.sample == NULL
        || position_world_m == NULL)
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

    /* Stage one: thermodynamics. Never sample wind after atmosphere failure. */
    bbtc_eb_atmosphere_sample_long_double_t atmosphere = {0};

    const bbtc_status_e atmosphere_status = bbtc_eb_atmosphere_provider_sample_long_double(
        &composition->atmosphere,
        position_world_m,
        time_s,
        &atmosphere
    );

    if (atmosphere_status != BBTC_STATUS_SUCCESS)
    {
        return atmosphere_status;
    }

    /* Stage two: local air velocity, even for zero-density atmospheres. */
    bbtc_eb_vec3_long_double_t air_velocity = {0};

    const bbtc_status_e wind_status = bbtc_eb_wind_provider_sample_long_double(
        &composition->wind,
        position_world_m,
        time_s,
        &air_velocity
    );

    if (wind_status != BBTC_STATUS_SUCCESS)
    {
        return wind_status;
    }

    /* Publish only after the completed local B4 sample validates. */
    const bbtc_eb_environment_sample_long_double_t complete_sample =
    {
        .air_velocity_world_m_per_s = air_velocity,
        .temperature_k = atmosphere.temperature_k,
        .absolute_pressure_pa = atmosphere.absolute_pressure_pa,
        .air_density_kg_per_m3 = atmosphere.air_density_kg_per_m3,
        .speed_of_sound_m_per_s = atmosphere.speed_of_sound_m_per_s
    };

    const bbtc_status_e sample_status = bbtc_eb_environment_sample_validate_long_double(
        &complete_sample
    );

    if (sample_status != BBTC_STATUS_SUCCESS)
    {
        return sample_status;
    }

    *out_sample = complete_sample;
    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief B5 callback trampoline with the original borrowed composition context.
 *
 * The cast is safe because bind_long_double stores exactly a pointer to a
 * bbtc_eb_environment_composition_long_double_t in the B5 descriptor.
 */
static bbtc_status_e
bbtc_eb_environment_composition_b5_callback_long_double(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_environment_sample_long_double_t* out_sample
)
{
    return bbtc_eb_environment_composition_evaluate_long_double(
        (const bbtc_eb_environment_composition_long_double_t*)context,
        position_world_m,
        time_s,
        out_sample
    );
}

/**
 * @brief Bind a validated native-long-double composition as a B5 provider.
 *
 * Binding performs no sampling and takes no ownership. The composition and
 * both nested callback contexts must outlive use of the returned descriptor.
 */
bbtc_status_e
bbtc_eb_environment_composition_bind_long_double(
    const bbtc_eb_environment_composition_long_double_t* composition,
    bbtc_eb_environment_provider_long_double_t* out_provider
)
{
    if (out_provider == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_provider = (bbtc_eb_environment_provider_long_double_t){0};

    if (composition == NULL
        || composition->atmosphere.sample == NULL
        || composition->wind.sample == NULL)
    {
        return BBTC_STATUS_INVALID_ARGUMENT;
    }

    *out_provider = (bbtc_eb_environment_provider_long_double_t)
    {
        .sample = bbtc_eb_environment_composition_b5_callback_long_double,
        .context = composition
    };

    return BBTC_STATUS_SUCCESS;
}

/**
 * @file
 * @brief Borrowed local atmospheric-medium velocity providers (EB5.1).
 *
 * Wind is an air velocity in the same active reference axes as projectile
 * translational velocity. It is not projectile-relative velocity. No preferred
 * world axis, wind-speed bound, weather model, or coordinate transform is
 * imposed by this interface.
 *
 * All three precision families have the same semantics. Contexts are borrowed;
 * they may be null, must outlive their use, and must be safe for repeated and
 * out-of-order callback sampling. The caller is responsible for synchronization
 * if callback state can be mutated concurrently.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_WIND_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_WIND_PROVIDER_H

#include <bbtc/external_ballistics/vector.h>
#include <bbtc/status.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Sample native-float atmospheric-medium velocity.
 *
 * On success the callback initializes all three finite components of the
 * output vector in metres per second. Signed components are permitted.
 * A null context is valid. Providers must not retain request/output pointers.
 *
 * @param context Borrowed, optionally null model state.
 * @param position_world_m Finite projectile center-of-mass position in metres.
 * @param time_s Finite, nonnegative seconds from the initial state.
 * @param out_air_velocity_world_m_per_s Required complete velocity output, m/s.
 * @return BBTC_STATUS_SUCCESS, or a model-specific failure status.
 */
typedef bbtc_status_e
(*bbtc_eb_wind_provider_float_fn)(
    const void* context,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_vec3_float_t* out_air_velocity_world_m_per_s
);

/**
 * @brief Borrowed native-float wind-provider descriptor.
 *
 * The callback must be non-null; the context may be null. No ownership of
 * either callback storage or context passes to BBTC.
 */
typedef struct bbtc_eb_wind_provider_float_t
{
    /** Required native-float sampling callback. */
    bbtc_eb_wind_provider_float_fn sample;

    /** Optional borrowed callback context. */
    const void* context;
}
bbtc_eb_wind_provider_float_t;

/**
 * @brief Validate and dispatch one native-float wind request.
 *
 * A non-null output is zeroed before sampling and on all failures. Validation
 * precedence is: null required pointers/callback, request NaN, request infinity,
 * negative time, callback status, output NaN, then output infinity.
 * The callback executes exactly once when the request is valid. Its status is
 * propagated unchanged on failure. No implicit physics or speed limits apply.
 *
 * @param provider Required borrowed descriptor with a valid sample callback.
 * @param position_world_m Required finite active-reference position in metres.
 * @param time_s Finite, nonnegative simulation time in seconds.
 * @param out_air_velocity_world_m_per_s Required velocity destination, m/s.
 * @return Deterministic validation or callback status.
 */
bbtc_status_e
bbtc_eb_wind_provider_sample_float(
    const bbtc_eb_wind_provider_float_t* provider,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_vec3_float_t* out_air_velocity_world_m_per_s
);

/**
 * @brief Sample native-double atmospheric-medium velocity.
 *
 * On success the callback initializes all three finite components of the
 * output vector in metres per second. Signed components are permitted.
 * A null context is valid. Providers must not retain request/output pointers.
 *
 * @param context Borrowed, optionally null model state.
 * @param position_world_m Finite projectile center-of-mass position in metres.
 * @param time_s Finite, nonnegative seconds from the initial state.
 * @param out_air_velocity_world_m_per_s Required complete velocity output, m/s.
 * @return BBTC_STATUS_SUCCESS, or a model-specific failure status.
 */
typedef bbtc_status_e
(*bbtc_eb_wind_provider_double_fn)(
    const void* context,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_vec3_double_t* out_air_velocity_world_m_per_s
);

/**
 * @brief Borrowed native-double wind-provider descriptor.
 *
 * The callback must be non-null; the context may be null. No ownership of
 * either callback storage or context passes to BBTC.
 */
typedef struct bbtc_eb_wind_provider_double_t
{
    /** Required native-double sampling callback. */
    bbtc_eb_wind_provider_double_fn sample;

    /** Optional borrowed callback context. */
    const void* context;
}
bbtc_eb_wind_provider_double_t;

/**
 * @brief Validate and dispatch one native-double wind request.
 *
 * A non-null output is zeroed before sampling and on all failures. Validation
 * precedence is: null required pointers/callback, request NaN, request infinity,
 * negative time, callback status, output NaN, then output infinity.
 * The callback executes exactly once when the request is valid. Its status is
 * propagated unchanged on failure. No implicit physics or speed limits apply.
 *
 * @param provider Required borrowed descriptor with a valid sample callback.
 * @param position_world_m Required finite active-reference position in metres.
 * @param time_s Finite, nonnegative simulation time in seconds.
 * @param out_air_velocity_world_m_per_s Required velocity destination, m/s.
 * @return Deterministic validation or callback status.
 */
bbtc_status_e
bbtc_eb_wind_provider_sample_double(
    const bbtc_eb_wind_provider_double_t* provider,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_vec3_double_t* out_air_velocity_world_m_per_s
);

/**
 * @brief Sample native-long-double atmospheric-medium velocity.
 *
 * On success the callback initializes all three finite components of the
 * output vector in metres per second. Signed components are permitted.
 * A null context is valid. Providers must not retain request/output pointers.
 *
 * @param context Borrowed, optionally null model state.
 * @param position_world_m Finite projectile center-of-mass position in metres.
 * @param time_s Finite, nonnegative seconds from the initial state.
 * @param out_air_velocity_world_m_per_s Required complete velocity output, m/s.
 * @return BBTC_STATUS_SUCCESS, or a model-specific failure status.
 */
typedef bbtc_status_e
(*bbtc_eb_wind_provider_long_double_fn)(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_vec3_long_double_t* out_air_velocity_world_m_per_s
);

/**
 * @brief Borrowed native-long-double wind-provider descriptor.
 *
 * The callback must be non-null; the context may be null. No ownership of
 * either callback storage or context passes to BBTC.
 */
typedef struct bbtc_eb_wind_provider_long_double_t
{
    /** Required native-long-double sampling callback. */
    bbtc_eb_wind_provider_long_double_fn sample;

    /** Optional borrowed callback context. */
    const void* context;
}
bbtc_eb_wind_provider_long_double_t;

/**
 * @brief Validate and dispatch one native-long-double wind request.
 *
 * A non-null output is zeroed before sampling and on all failures. Validation
 * precedence is: null required pointers/callback, request NaN, request infinity,
 * negative time, callback status, output NaN, then output infinity.
 * The callback executes exactly once when the request is valid. Its status is
 * propagated unchanged on failure. No implicit physics or speed limits apply.
 *
 * @param provider Required borrowed descriptor with a valid sample callback.
 * @param position_world_m Required finite active-reference position in metres.
 * @param time_s Finite, nonnegative simulation time in seconds.
 * @param out_air_velocity_world_m_per_s Required velocity destination, m/s.
 * @return Deterministic validation or callback status.
 */
bbtc_status_e
bbtc_eb_wind_provider_sample_long_double(
    const bbtc_eb_wind_provider_long_double_t* provider,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_vec3_long_double_t* out_air_velocity_world_m_per_s
);

#ifdef __cplusplus
    }    /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_WIND_PROVIDER_H */

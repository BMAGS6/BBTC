/**
 * @file
 * @brief Ordered atmosphere/wind composition and B5 provider binding.
 *
 * EB5.1 combines two independent sampled values into the sealed B4 record.
 * The existing B5 interface remains the ordinary consumer-facing entry point.
 * Composition is optional: direct B5 providers continue to work unchanged.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_ENVIRONMENT_COMPOSITION_H
#define BBTC_EXTERNAL_BALLISTICS_ENVIRONMENT_COMPOSITION_H

#include <bbtc/external_ballistics/atmosphere_provider.h>
#include <bbtc/external_ballistics/wind_provider.h>
#include <bbtc/external_ballistics/environment_provider.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief An ordered pair of independently borrowed atmosphere/wind providers.
 *
 * Both descriptors are stored *by value* in declaration order, but each
 * nested context remains owned by its caller. The composition itself is
 * mutable only by its owner; sampling never caches or changes its contents.
 * If shared across threads, the caller must ensure stable synchronized state.
 */
typedef struct bbtc_eb_environment_composition_float_t
{
    /** Sample thermodynamic scalars first; failure suppresses wind sampling. */
    bbtc_eb_atmosphere_provider_float_t atmosphere;

    /** Sample active-frame air velocity second, even in exact vacuum. */
    bbtc_eb_wind_provider_float_t wind;
}
bbtc_eb_environment_composition_float_t;

/**
 * @brief Evaluate one complete B4 environment from two providers (float).
 *
 * Output starts as the exact all-zero B4 record, which remains unchanged on
 * every failure. Both provider callback pointers must be nonnull *before*
 * numerical request inspection. Request NaN takes precedence over infinity,
 * and infinity over negative time. Position may be negative on any axis.
 *
 * After validating the request, this function dispatches atmosphere exactly
 * once. If it fails, wind is NOT invoked and its exact status is returned.
 * Otherwise wind is dispatched exactly once (including at zero density).
 * A failure from wind propagates unchanged. On two successes a B4 sample is
 * assembled locally and validated by the sealed B4 validator; only then is
 * the complete value committed to caller storage.
 *
 * No coordinate conversion, altitude assumption, weather defaults, equation
 * of state, heap allocation, or hidden state is introduced at this boundary.
 * Inputs and outputs must be distinct, nonoverlapping objects.
 *
 * @param composition Borrowed composition with two valid callbacks.
 * @param position_world_m Projectile centre-of-mass position in metres.
 * @param time_s Finite, nonnegative seconds from initial state.
 * @param out_sample Required complete B4 destination; zero on any failure.
 * @return SUCCESS, request-validation status, or first provider failure.
 */
bbtc_status_e
bbtc_eb_environment_composition_evaluate_float(
    const bbtc_eb_environment_composition_float_t* composition,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_environment_sample_float_t* out_sample
);

/**
 * @brief Bind this composition into an ordinary sealed B5 provider (float).
 *
 * The resulting B5 descriptor's context is the *exact* address of the
 * caller-owned composition; it is not a heap-allocated copy. Its callback
 * delegates to bbtc_eb_environment_composition_evaluate_float(). Binding does
 * not sample either provider and does not inspect numerical model data.
 *
 * The composition and all nested callback contexts must outlive the B5
 * provider's use, including every intermediate numerical-integrator stage.
 * Moving/copying the composition requires rebinding to its new address.
 *
 * If out_provider is nonnull, the descriptor is zeroed before structural
 * validation and remains exactly zero on failure. Null output is an error.
 * No global cache, reference count, allocation or hidden ownership exists.
 *
 * @param composition Required borrowed composition with two callbacks.
 * @param out_provider Required destination for a B5 provider descriptor.
 * @return SUCCESS or INVALID_ARGUMENT; no callbacks are invoked by binding.
 */
bbtc_status_e
bbtc_eb_environment_composition_bind_float(
    const bbtc_eb_environment_composition_float_t* composition,
    bbtc_eb_environment_provider_float_t* out_provider
);

/**
 * @brief An ordered pair of independently borrowed atmosphere/wind providers.
 *
 * Both descriptors are stored *by value* in declaration order, but each
 * nested context remains owned by its caller. The composition itself is
 * mutable only by its owner; sampling never caches or changes its contents.
 * If shared across threads, the caller must ensure stable synchronized state.
 */
typedef struct bbtc_eb_environment_composition_double_t
{
    /** Sample thermodynamic scalars first; failure suppresses wind sampling. */
    bbtc_eb_atmosphere_provider_double_t atmosphere;

    /** Sample active-frame air velocity second, even in exact vacuum. */
    bbtc_eb_wind_provider_double_t wind;
}
bbtc_eb_environment_composition_double_t;

/**
 * @brief Evaluate one complete B4 environment from two providers (double).
 *
 * Output starts as the exact all-zero B4 record, which remains unchanged on
 * every failure. Both provider callback pointers must be nonnull *before*
 * numerical request inspection. Request NaN takes precedence over infinity,
 * and infinity over negative time. Position may be negative on any axis.
 *
 * After validating the request, this function dispatches atmosphere exactly
 * once. If it fails, wind is NOT invoked and its exact status is returned.
 * Otherwise wind is dispatched exactly once (including at zero density).
 * A failure from wind propagates unchanged. On two successes a B4 sample is
 * assembled locally and validated by the sealed B4 validator; only then is
 * the complete value committed to caller storage.
 *
 * No coordinate conversion, altitude assumption, weather defaults, equation
 * of state, heap allocation, or hidden state is introduced at this boundary.
 * Inputs and outputs must be distinct, nonoverlapping objects.
 *
 * @param composition Borrowed composition with two valid callbacks.
 * @param position_world_m Projectile centre-of-mass position in metres.
 * @param time_s Finite, nonnegative seconds from initial state.
 * @param out_sample Required complete B4 destination; zero on any failure.
 * @return SUCCESS, request-validation status, or first provider failure.
 */
bbtc_status_e
bbtc_eb_environment_composition_evaluate_double(
    const bbtc_eb_environment_composition_double_t* composition,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_environment_sample_double_t* out_sample
);

/**
 * @brief Bind this composition into an ordinary sealed B5 provider (double).
 *
 * The resulting B5 descriptor's context is the *exact* address of the
 * caller-owned composition; it is not a heap-allocated copy. Its callback
 * delegates to bbtc_eb_environment_composition_evaluate_double(). Binding does
 * not sample either provider and does not inspect numerical model data.
 *
 * The composition and all nested callback contexts must outlive the B5
 * provider's use, including every intermediate numerical-integrator stage.
 * Moving/copying the composition requires rebinding to its new address.
 *
 * If out_provider is nonnull, the descriptor is zeroed before structural
 * validation and remains exactly zero on failure. Null output is an error.
 * No global cache, reference count, allocation or hidden ownership exists.
 *
 * @param composition Required borrowed composition with two callbacks.
 * @param out_provider Required destination for a B5 provider descriptor.
 * @return SUCCESS or INVALID_ARGUMENT; no callbacks are invoked by binding.
 */
bbtc_status_e
bbtc_eb_environment_composition_bind_double(
    const bbtc_eb_environment_composition_double_t* composition,
    bbtc_eb_environment_provider_double_t* out_provider
);

/**
 * @brief An ordered pair of independently borrowed atmosphere/wind providers.
 *
 * Both descriptors are stored *by value* in declaration order, but each
 * nested context remains owned by its caller. The composition itself is
 * mutable only by its owner; sampling never caches or changes its contents.
 * If shared across threads, the caller must ensure stable synchronized state.
 */
typedef struct bbtc_eb_environment_composition_long_double_t
{
    /** Sample thermodynamic scalars first; failure suppresses wind sampling. */
    bbtc_eb_atmosphere_provider_long_double_t atmosphere;

    /** Sample active-frame air velocity second, even in exact vacuum. */
    bbtc_eb_wind_provider_long_double_t wind;
}
bbtc_eb_environment_composition_long_double_t;

/**
 * @brief Evaluate one complete B4 environment from two providers (long double).
 *
 * Output starts as the exact all-zero B4 record, which remains unchanged on
 * every failure. Both provider callback pointers must be nonnull *before*
 * numerical request inspection. Request NaN takes precedence over infinity,
 * and infinity over negative time. Position may be negative on any axis.
 *
 * After validating the request, this function dispatches atmosphere exactly
 * once. If it fails, wind is NOT invoked and its exact status is returned.
 * Otherwise wind is dispatched exactly once (including at zero density).
 * A failure from wind propagates unchanged. On two successes a B4 sample is
 * assembled locally and validated by the sealed B4 validator; only then is
 * the complete value committed to caller storage.
 *
 * No coordinate conversion, altitude assumption, weather defaults, equation
 * of state, heap allocation, or hidden state is introduced at this boundary.
 * Inputs and outputs must be distinct, nonoverlapping objects.
 *
 * @param composition Borrowed composition with two valid callbacks.
 * @param position_world_m Projectile centre-of-mass position in metres.
 * @param time_s Finite, nonnegative seconds from initial state.
 * @param out_sample Required complete B4 destination; zero on any failure.
 * @return SUCCESS, request-validation status, or first provider failure.
 */
bbtc_status_e
bbtc_eb_environment_composition_evaluate_long_double(
    const bbtc_eb_environment_composition_long_double_t* composition,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_environment_sample_long_double_t* out_sample
);

/**
 * @brief Bind this composition into an ordinary sealed B5 provider (long double).
 *
 * The resulting B5 descriptor's context is the *exact* address of the
 * caller-owned composition; it is not a heap-allocated copy. Its callback
 * delegates to bbtc_eb_environment_composition_evaluate_long_double(). Binding does
 * not sample either provider and does not inspect numerical model data.
 *
 * The composition and all nested callback contexts must outlive the B5
 * provider's use, including every intermediate numerical-integrator stage.
 * Moving/copying the composition requires rebinding to its new address.
 *
 * If out_provider is nonnull, the descriptor is zeroed before structural
 * validation and remains exactly zero on failure. Null output is an error.
 * No global cache, reference count, allocation or hidden ownership exists.
 *
 * @param composition Required borrowed composition with two callbacks.
 * @param out_provider Required destination for a B5 provider descriptor.
 * @return SUCCESS or INVALID_ARGUMENT; no callbacks are invoked by binding.
 */
bbtc_status_e
bbtc_eb_environment_composition_bind_long_double(
    const bbtc_eb_environment_composition_long_double_t* composition,
    bbtc_eb_environment_provider_long_double_t* out_provider
);


#ifdef __cplusplus
    }    /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_ENVIRONMENT_COMPOSITION_H */

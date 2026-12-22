/**
 * @file
 * @brief Explicit local-world mapping for the opt-in USSA76 A1 evaluator.
 *
 * @details This adapter supplies the existing EB5.1 atmosphere-provider
 * callback. It introduces no new atmospheric physics: it maps a position in
 * an application-chosen metre-valued frame to a geometric altitude and then
 * calls the native direct-A1 evaluator. The mapping is a plane-parallel local
 * approximation, not a geoid, ellipsoid, terrain, or curved-Earth conversion.
 * The application must choose a reference point and altitude consistently.
 *
 * No implicit axis, weather, wind, time evolution, coordinate scale, gravity,
 * or fallback is supplied. Use an independent wind provider when composing a
 * complete EB5.1 environment. This candidate is available only when the
 * BBTC_ENABLE_USSA76_A1 build option is enabled.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_USSA76_A1_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_USSA76_A1_PROVIDER_H

#include <bbtc/external_ballistics/atmosphere_provider.h>
#include <bbtc/external_ballistics/ussa76_a1.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Borrowed native-float A1 model and local position-to-altitude map.
 *
 * The model must be successfully initialized by bbtc_eb_ussa76_a1_init_float().
 * All members are caller-owned and must remain immutable throughout sampling.
 * After synchronized publication, multiple readers may share the record and
 * its model while both owners keep them alive. Moving either object requires
 * updating the relevant borrowed pointer or provider descriptor.
 */
typedef struct bbtc_eb_ussa76_a1_provider_float_t
{
    /** Required borrowed, initialized native-float direct-A1 model. */
    const bbtc_eb_ussa76_a1_float_t* model;

    /** World position assigned the reference geometric altitude, in metres. */
    bbtc_eb_vec3_float_t origin_world_m;

    /** Finite dimensionless world-up direction, already unit length. */
    bbtc_eb_vec3_float_t up_world_unit;

    /** Geometric height of origin above USSA76 mean sea level, in metres. */
    float origin_geometric_altitude_m;
} bbtc_eb_ussa76_a1_provider_float_t;

/** @brief Native-double equivalent of bbtc_eb_ussa76_a1_provider_float_t. */
typedef struct bbtc_eb_ussa76_a1_provider_double_t
{
    /** Required borrowed, initialized native-double direct-A1 model. */
    const bbtc_eb_ussa76_a1_double_t* model;

    /** World position assigned the reference geometric altitude, in metres. */
    bbtc_eb_vec3_double_t origin_world_m;

    /** Finite dimensionless world-up direction, already unit length. */
    bbtc_eb_vec3_double_t up_world_unit;

    /** Geometric height of origin above USSA76 mean sea level, in metres. */
    double origin_geometric_altitude_m;
} bbtc_eb_ussa76_a1_provider_double_t;

/** @brief Native-long-double equivalent of bbtc_eb_ussa76_a1_provider_float_t. */
typedef struct bbtc_eb_ussa76_a1_provider_long_double_t
{
    /** Required borrowed, initialized native-long-double direct-A1 model. */
    const bbtc_eb_ussa76_a1_long_double_t* model;

    /** World position assigned the reference geometric altitude, in metres. */
    bbtc_eb_vec3_long_double_t origin_world_m;

    /** Finite dimensionless world-up direction, already unit length. */
    bbtc_eb_vec3_long_double_t up_world_unit;

    /** Geometric height of origin above USSA76 mean sea level, in metres. */
    long double origin_geometric_altitude_m;
} bbtc_eb_ussa76_a1_provider_long_double_t;

/**
 * @brief Sample native-float A1 through the EB5.1 atmosphere callback ABI.
 *
 * The caller may place this function and the address of a provider record in
 * bbtc_eb_atmosphere_provider_float_t, then use the ordinary EB5.1 dispatcher
 * or environment composition. A direct callback call is also validated.
 *
 * Geometric altitude is computed in native precision as
 * origin_geometric_altitude_m + dot(position_world_m - origin_world_m,
 * up_world_unit). Coordinates must already be in metres. Up is checked by
 * squared length against one within 16 native machine epsilons, but is never
 * normalized or changed. This tolerance admits roundoff in a supplied unit
 * vector; it is not permission to use a scaled or skewed coordinate system.
 * Only the final mapped altitude must lie in the inclusive [0, 86'000] m A1
 * domain; the reference point itself may lie outside that interval. Floating
 * arithmetic may round a mapped boundary, so callers needing an exact A1
 * threshold should supply a frame that represents it without cancellation.
 *
 * For a nonnull output, the entire sample starts as exact positive zero and
 * stays there on failure. Validation order is null required pointers, then
 * request NaN/infinity/negative time (the EB5.1 request order), then mapping
 * NaN/infinity, non-nearest rounding mode, invalid finite up direction,
 * mapping arithmetic failure, and finally direct-A1 status. No model context
 * is copied, cached, or mutated. Simulation time is validated but does not
 * change this fixed reference atmosphere. Input and output objects must not
 * overlap. The caller must keep the context and model immutable and alive.
 *
 * @param context Borrowed bbtc_eb_ussa76_a1_provider_float_t; required.
 * @param position_world_m Required finite metre-valued world position.
 * @param time_s Finite nonnegative simulation seconds; no weather evolution.
 * @param out_sample Required complete native-float EB5.1 sample destination.
 * @return The stated request or mapping status, or the direct-A1 status.
 */
bbtc_status_e bbtc_eb_ussa76_a1_provider_sample_float(
    const void* context,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_atmosphere_sample_float_t* out_sample
);

/**
 * @brief Native-double mapping with the float callback's ownership, units,
 * validation order, zero-on-failure and plane-parallel semantics.
 * @param context Borrowed bbtc_eb_ussa76_a1_provider_double_t; required.
 * @param position_world_m Required finite metre-valued world position.
 * @param time_s Finite nonnegative simulation seconds; no weather evolution.
 * @param out_sample Required complete native-double EB5.1 sample destination.
 * @return The stated request or mapping status, or the direct-A1 status.
 */
bbtc_status_e bbtc_eb_ussa76_a1_provider_sample_double(
    const void* context,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_atmosphere_sample_double_t* out_sample
);

/**
 * @brief Native-long-double mapping with the float callback's ownership,
 * units, validation order, zero-on-failure and plane-parallel semantics.
 * @param context Borrowed bbtc_eb_ussa76_a1_provider_long_double_t; required.
 * @param position_world_m Required finite metre-valued world position.
 * @param time_s Finite nonnegative simulation seconds; no weather evolution.
 * @param out_sample Required complete native-long-double EB5.1 destination.
 * @return The stated request or mapping status, or the direct-A1 status.
 */
bbtc_status_e bbtc_eb_ussa76_a1_provider_sample_long_double(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_atmosphere_sample_long_double_t* out_sample
);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_USSA76_A1_PROVIDER_H */

/**
 * @file
 * @brief Borrowed position/time-dependent atmosphere sampling.
 *
 * EB5.1 supplies a generic provider layer, not a specific atmosphere law.
 * Models may be BBTC-owned or external; neither choice changes this API.
 * Dispatch is fail-closed and independent of hidden mutable global state.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_ATMOSPHERE_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_ATMOSPHERE_PROVIDER_H

#include <bbtc/external_ballistics/atmosphere_sample.h>
#include <bbtc/external_ballistics/vector.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Sample local thermodynamics at an arbitrary active-frame position.
 *
 * Position is the projectile center of mass, in metres in the active BBTC
 * world/reference axes. Time is finite seconds since the initial state and
 * may be zero, but not negative. The callback fills *every* named field.
 * The caller retains ownership of context and must keep it alive throughout
 * sampling, including intermediate integration stages. Null context is legal.
 *
 * Callbacks must accept repeated and out-of-order requests. They should
 * obtain mutually consistent physical values from a stable model snapshot.
 *
 * @param context Borrowed caller-owned pointer, possibly null.
 * @param position_world_m Finite active-frame position in metres.
 * @param time_s Finite, nonnegative simulation time in seconds.
 * @param out_sample Destination for one complete thermodynamic sample.
 * @return SUCCESS or the callback-specific BBTC error status.
 */
typedef bbtc_status_e
(*bbtc_eb_atmosphere_provider_float_fn)(
    const void* context,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_atmosphere_sample_float_t* out_sample
);

/**
 * @brief Borrowed native-float atmosphere-provider descriptor.
 *
 * The descriptor owns neither its callback nor its opaque context. It may be
 * copied by value; the context must outlive every dispatch that uses it.
 */
typedef struct bbtc_eb_atmosphere_provider_float_t
{
    /** Required callback invoked exactly once for a valid request. */
    bbtc_eb_atmosphere_provider_float_fn sample;

    /** Optional borrowed context; null is valid. */
    const void* context;
}
bbtc_eb_atmosphere_provider_float_t;

/**
 * @brief Dispatch and validate one atmosphere-provider request (float).
 *
 * For a nonnull output, writes the exact all-zero sample before checking
 * provider, callback, position, or numerical inputs. Structural errors take
 * precedence, then NaN anywhere in the position/time, then infinity,
 * then negative time. Valid requests invoke the callback exactly once.
 * Callback failures propagate unchanged; successful output is validated by
 * bbtc_eb_atmosphere_sample_validate_float(). Every error leaves a zero output.
 *
 * This function does not cache or clamp and does not assume that callback
 * requests arrive in chronological order. Inputs and outputs must not alias.
 *
 * @param provider Required borrowed descriptor with nonnull callback.
 * @param position_world_m Required finite position in active-frame metres.
 * @param time_s Finite seconds since initial state; must be nonnegative.
 * @param out_sample Required output; exact zero on any reported failure.
 * @return SUCCESS or a deterministic validation/provider error.
 */
bbtc_status_e
bbtc_eb_atmosphere_provider_sample_float(
    const bbtc_eb_atmosphere_provider_float_t* provider,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_atmosphere_sample_float_t* out_sample
);

/**
 * @brief Sample local thermodynamics at an arbitrary active-frame position.
 *
 * Position is the projectile center of mass, in metres in the active BBTC
 * world/reference axes. Time is finite seconds since the initial state and
 * may be zero, but not negative. The callback fills *every* named field.
 * The caller retains ownership of context and must keep it alive throughout
 * sampling, including intermediate integration stages. Null context is legal.
 *
 * Callbacks must accept repeated and out-of-order requests. They should
 * obtain mutually consistent physical values from a stable model snapshot.
 *
 * @param context Borrowed caller-owned pointer, possibly null.
 * @param position_world_m Finite active-frame position in metres.
 * @param time_s Finite, nonnegative simulation time in seconds.
 * @param out_sample Destination for one complete thermodynamic sample.
 * @return SUCCESS or the callback-specific BBTC error status.
 */
typedef bbtc_status_e
(*bbtc_eb_atmosphere_provider_double_fn)(
    const void* context,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_atmosphere_sample_double_t* out_sample
);

/**
 * @brief Borrowed native-double atmosphere-provider descriptor.
 *
 * The descriptor owns neither its callback nor its opaque context. It may be
 * copied by value; the context must outlive every dispatch that uses it.
 */
typedef struct bbtc_eb_atmosphere_provider_double_t
{
    /** Required callback invoked exactly once for a valid request. */
    bbtc_eb_atmosphere_provider_double_fn sample;

    /** Optional borrowed context; null is valid. */
    const void* context;
}
bbtc_eb_atmosphere_provider_double_t;

/**
 * @brief Dispatch and validate one atmosphere-provider request (double).
 *
 * For a nonnull output, writes the exact all-zero sample before checking
 * provider, callback, position, or numerical inputs. Structural errors take
 * precedence, then NaN anywhere in the position/time, then infinity,
 * then negative time. Valid requests invoke the callback exactly once.
 * Callback failures propagate unchanged; successful output is validated by
 * bbtc_eb_atmosphere_sample_validate_double(). Every error leaves a zero output.
 *
 * This function does not cache or clamp and does not assume that callback
 * requests arrive in chronological order. Inputs and outputs must not alias.
 *
 * @param provider Required borrowed descriptor with nonnull callback.
 * @param position_world_m Required finite position in active-frame metres.
 * @param time_s Finite seconds since initial state; must be nonnegative.
 * @param out_sample Required output; exact zero on any reported failure.
 * @return SUCCESS or a deterministic validation/provider error.
 */
bbtc_status_e
bbtc_eb_atmosphere_provider_sample_double(
    const bbtc_eb_atmosphere_provider_double_t* provider,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_atmosphere_sample_double_t* out_sample
);

/**
 * @brief Sample local thermodynamics at an arbitrary active-frame position.
 *
 * Position is the projectile center of mass, in metres in the active BBTC
 * world/reference axes. Time is finite seconds since the initial state and
 * may be zero, but not negative. The callback fills *every* named field.
 * The caller retains ownership of context and must keep it alive throughout
 * sampling, including intermediate integration stages. Null context is legal.
 *
 * Callbacks must accept repeated and out-of-order requests. They should
 * obtain mutually consistent physical values from a stable model snapshot.
 *
 * @param context Borrowed caller-owned pointer, possibly null.
 * @param position_world_m Finite active-frame position in metres.
 * @param time_s Finite, nonnegative simulation time in seconds.
 * @param out_sample Destination for one complete thermodynamic sample.
 * @return SUCCESS or the callback-specific BBTC error status.
 */
typedef bbtc_status_e
(*bbtc_eb_atmosphere_provider_long_double_fn)(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_atmosphere_sample_long_double_t* out_sample
);

/**
 * @brief Borrowed native-long-double atmosphere-provider descriptor.
 *
 * The descriptor owns neither its callback nor its opaque context. It may be
 * copied by value; the context must outlive every dispatch that uses it.
 */
typedef struct bbtc_eb_atmosphere_provider_long_double_t
{
    /** Required callback invoked exactly once for a valid request. */
    bbtc_eb_atmosphere_provider_long_double_fn sample;

    /** Optional borrowed context; null is valid. */
    const void* context;
}
bbtc_eb_atmosphere_provider_long_double_t;

/**
 * @brief Dispatch and validate one atmosphere-provider request (long double).
 *
 * For a nonnull output, writes the exact all-zero sample before checking
 * provider, callback, position, or numerical inputs. Structural errors take
 * precedence, then NaN anywhere in the position/time, then infinity,
 * then negative time. Valid requests invoke the callback exactly once.
 * Callback failures propagate unchanged; successful output is validated by
 * bbtc_eb_atmosphere_sample_validate_long_double(). Every error leaves a zero output.
 *
 * This function does not cache or clamp and does not assume that callback
 * requests arrive in chronological order. Inputs and outputs must not alias.
 *
 * @param provider Required borrowed descriptor with nonnull callback.
 * @param position_world_m Required finite position in active-frame metres.
 * @param time_s Finite seconds since initial state; must be nonnegative.
 * @param out_sample Required output; exact zero on any reported failure.
 * @return SUCCESS or a deterministic validation/provider error.
 */
bbtc_status_e
bbtc_eb_atmosphere_provider_sample_long_double(
    const bbtc_eb_atmosphere_provider_long_double_t* provider,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_atmosphere_sample_long_double_t* out_sample
);


#ifdef __cplusplus
    }    /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_ATMOSPHERE_PROVIDER_H */

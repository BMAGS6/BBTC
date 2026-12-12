/**
 * @file body_rate_aerodynamic_coefficient_provider.h
 * @brief EB4.2 body-rate-aware aerodynamic-coefficient provider boundary.
 *
 * EB4.2 extends BBTC's aerodynamic-model plug-in architecture without mutating
 * the sealed EB3 generic provider. The new provider receives the same Mach
 * number and EB3.2 aerodynamic angles plus the already-derived EB4.1
 * dimensionless body-rate coordinates
 *
 *     p_hat = p_B * d / (2 * V)
 *     q_hat = q_B * d / (2 * V)
 *     r_hat = r_B * d / (2 * V)
 *
 * and returns the existing six general body-axis aerodynamic coefficients.
 *
 * This facility is intentionally an information boundary, not an aerodynamic
 * law. It does not define roll, pitch, or yaw damping derivatives; does not
 * manufacture Magnus physics; and does not add another propagated spin state.
 * Ordinary rigid-body gyroscopic coupling remains the responsibility of the
 * sealed EB1.1 Euler equations.
 *
 * Dispatch is fail-closed and transactional. Caller-visible output is cleared
 * before later validation, callback execution occurs against private local
 * storage, and only a completely successful and validated result is committed.
 *
 * Every scalar family is native. Float remains float, double remains double,
 * and long double remains long double.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_BODY_RATE_AERODYNAMIC_COEFFICIENT_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_BODY_RATE_AERODYNAMIC_COEFFICIENT_PROVIDER_H 1

#include <bbtc/external_ballistics/aerodynamic_coefficient_provider.h>
#include <bbtc/external_ballistics/dimensionless_body_rates.h>
#include <bbtc/status.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Native-float body-rate aerodynamic-coefficient callback.
 *
 * @details
 * `context` is borrowed caller-owned storage and may be null when the concrete
 * callback permits it.
 *
 * `aerodynamic_angles` and `dimensionless_body_rates` are read-only request
 * records whose addresses are valid only for the duration of the call. A
 * callback must not retain either pointer.
 *
 * On callback entry every coefficient field in `out_result` is exact positive
 * zero and its applicability mask is `BBTC_APPLICABILITY_NONE_REPORTED`.
 *
 * A successful callback must initialize the complete result. The public
 * dispatcher validates successful coefficient finiteness and applicability
 * bits before exposing the result to the original caller.
 */
typedef bbtc_status_e
(*bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_fn)(
    const void* context,
    float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_float_t* dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_float_t* out_result
);


/** @brief Native-double body-rate aerodynamic-coefficient callback. */
typedef bbtc_status_e
(*bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_fn)(
    const void* context,
    double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_double_t* dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_double_t* out_result
);


/** @brief Native-long-double body-rate aerodynamic-coefficient callback. */
typedef bbtc_status_e
(*bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_fn)(
    const void* context,
    long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_long_double_t*
        dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t* out_result
);


/**
 * @brief Native-float body-rate aerodynamic-coefficient provider descriptor.
 *
 * `context` remains borrowed. BBTC never allocates, frees, clones, or assumes
 * ownership of it.
 */
typedef struct bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t
{
    /** Concrete body-rate-aware coefficient callback. */
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_fn evaluate;

    /** Borrowed callback context; null is allowed when the callback allows it. */
    const void* context;
}
bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t;


/** @brief Native-double body-rate aerodynamic-coefficient provider descriptor. */
typedef struct bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t
{
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_fn evaluate;
    const void* context;
}
bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t;


/**
 * @brief Native-long-double body-rate aerodynamic-coefficient provider
 *        descriptor.
 */
typedef struct bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t
{
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_fn evaluate;
    const void* context;
}
bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t;


/**
 * @brief Dispatch one native-float body-rate aerodynamic-coefficient request.
 *
 * @details
 * The complete numeric request is Mach, alpha, beta, p-hat, q-hat, and r-hat.
 * NaN has global precedence over infinity. Mach must be nonnegative; alpha and
 * beta use the already sealed EB3 domains.
 *
 * Valid Mach and aerodynamic-angle values are forwarded without numerical
 * rewriting. Exact-zero body-rate coordinates alone are canonicalized to
 * positive zero before callback observation.
 *
 * The callback is invoked exactly once for a request that passes generic
 * validation and zero times for a rejected request.
 *
 * On every failure with non-null output, all coefficient fields are exact
 * positive zero and `applicability_flags` is
 * `BBTC_APPLICABILITY_NONE_REPORTED`.
 */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_float(
    const bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t* provider,
    float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_float_t* dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_float_t* out_result
);


/** @brief Native-double dispatch with identical EB4.2 semantics. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_double(
    const bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t* provider,
    double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_double_t* dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_double_t* out_result
);


/** @brief Native-long-double dispatch with identical EB4.2 semantics. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_long_double(
    const
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t*
            provider,
    long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_long_double_t*
        dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t* out_result
);


/**
 * @brief Adapt a sealed native-float EB3 provider to the EB4.2 boundary.
 *
 * @details
 * Binding does not invoke the legacy callback and does not copy the legacy
 * provider descriptor. On success the returned EB4.2 provider borrows the
 * exact address of `legacy_provider`.
 *
 * The caller must therefore keep that exact descriptor object alive and
 * semantically immutable for as long as the adapted provider may be evaluated.
 * Copying the legacy descriptor elsewhere does not retarget an already bound
 * adapter.
 *
 * The adapter deliberately ignores body-rate values. It adds no damping law
 * and no applicability penalty merely because the legacy model is
 * rate-independent.
 */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_float(
    const bbtc_eb_aerodynamic_coefficient_provider_float_t* legacy_provider,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t* out_provider
);


/** @brief Native-double legacy-provider adapter binding. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_double(
    const bbtc_eb_aerodynamic_coefficient_provider_double_t* legacy_provider,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t* out_provider
);


/** @brief Native-long-double legacy-provider adapter binding. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_long_double(
    const
        bbtc_eb_aerodynamic_coefficient_provider_long_double_t*
            legacy_provider,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t*
        out_provider
);

#ifdef __cplusplus
    }   /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_BODY_RATE_AERODYNAMIC_COEFFICIENT_PROVIDER_H */

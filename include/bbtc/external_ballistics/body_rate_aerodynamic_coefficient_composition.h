/**
 * @file body_rate_aerodynamic_coefficient_composition.h
 * @brief EB4.4 ordered binary composition of body-rate aerodynamic providers.
 *
 * EB4.4 composes two already-valid EB4.2 body-rate-aware aerodynamic
 * coefficient providers into one additive coefficient result.
 *
 * The physical interpretation of the operands is deliberately generic. The
 * composer does not know whether either provider represents static
 * aerodynamics, rotational damping, Magnus physics, or another future additive
 * contribution. Its coefficient law is simply component-wise addition.
 *
 * Evaluation order is part of the public contract: `first_provider` is
 * dispatched before `second_provider`. Provider callbacks may have
 * caller-visible side effects, so this order is intentionally observable.
 *
 * The composition record stores provider descriptors by value. Their opaque
 * contexts remain borrowed according to each nested provider's own lifetime
 * contract. No nested context object is cloned, owned, retargeted, or freed.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_BODY_RATE_AERODYNAMIC_COEFFICIENT_COMPOSITION_H
#define BBTC_EXTERNAL_BALLISTICS_BODY_RATE_AERODYNAMIC_COEFFICIENT_COMPOSITION_H 1

#include <bbtc/external_ballistics/body_rate_aerodynamic_coefficient_provider.h>
#include <bbtc/status.h>

#ifdef __cplusplus
    extern "C" {
#endif

/** @brief Native-float ordered binary EB4.2-provider composition. */
typedef struct bbtc_eb_body_rate_aerodynamic_coefficient_composition_float_t
{
    /** Provider dispatched first. */
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t first_provider;

    /** Provider dispatched second after the first provider succeeds. */
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t second_provider;
}
bbtc_eb_body_rate_aerodynamic_coefficient_composition_float_t;


/** @brief Native-double ordered binary EB4.2-provider composition. */
typedef struct bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t
{
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t first_provider;
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t second_provider;
}
bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t;


/** @brief Native-long-double ordered binary EB4.2-provider composition. */
typedef struct bbtc_eb_body_rate_aerodynamic_coefficient_composition_long_double_t
{
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t
        first_provider;

    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t
        second_provider;
}
bbtc_eb_body_rate_aerodynamic_coefficient_composition_long_double_t;


/**
 * @brief Structurally validate one native-float EB4.4 composition.
 *
 * Validation invokes neither nested callback. Null nested contexts are valid at
 * this generic layer because a concrete callback may legitimately accept one.
 */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_float(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_float_t*
        composition
);


/** @brief Native-double structural validation with identical semantics. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_double(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t*
        composition
);


/** @brief Native-long-double structural validation with identical semantics. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_validate_long_double(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_long_double_t*
        composition
);


/**
 * @brief Directly evaluate one native-float EB4.4 composition.
 *
 * @details
 * With non-null output, every failure leaves all six coefficients at exact
 * positive zero and applicability at `BBTC_APPLICABILITY_NONE_REPORTED`.
 *
 * Composition structure is validated before either nested dispatcher runs.
 * Numeric Mach, aerodynamic-angle, and dimensionless-rate validation remains
 * owned by the sealed EB4.2 dispatcher and is not duplicated here.
 *
 * The first provider is dispatched before the second. The second provider is
 * not dispatched if the first fails. Successful coefficient fields are added
 * component-by-component in native float arithmetic. A generated nonfinite sum
 * returns `BBTC_STATUS_NUMERICAL_FAILURE`. Exact zero sums are canonicalized to
 * positive zero before commit.
 *
 * Applicability is the exact bitwise OR of both successful nested results.
 * EB4.4 does not fabricate model-combination validation metadata.
 *
 * Storage overlap among input records and output is unsupported.
 */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_float(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_float_t*
        composition,
    float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_float_t* dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_float_t* out_result
);


/** @brief Native-double direct evaluation with identical EB4.4 semantics. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_double(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t*
        composition,
    double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_double_t* dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_double_t* out_result
);


/** @brief Native-long-double direct evaluation with identical semantics. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_evaluate_long_double(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_long_double_t*
        composition,
    long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_long_double_t*
        dimensionless_body_rates,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t* out_result
);


/**
 * @brief Bind a native-float composition as one EB4.2 provider.
 *
 * Binding invokes neither nested callback. On success the returned provider
 * borrows the exact address of `composition`. That exact composition object
 * must remain alive, acyclic, and semantically immutable while the bound
 * provider may be evaluated.
 *
 * Every failure with non-null output leaves an all-null provider descriptor.
 * Storage overlap between `composition` and `out_provider` is unsupported.
 */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_float(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_float_t*
        composition,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t* out_provider
);


/** @brief Native-double provider binding with identical EB4.4 semantics. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_double(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_double_t*
        composition,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t* out_provider
);


/** @brief Native-long-double provider binding with identical semantics. */
bbtc_status_e
bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_long_double(
    const bbtc_eb_body_rate_aerodynamic_coefficient_composition_long_double_t*
        composition,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t*
        out_provider
);

#ifdef __cplusplus
    }   /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_BODY_RATE_AERODYNAMIC_COEFFICIENT_COMPOSITION_H */

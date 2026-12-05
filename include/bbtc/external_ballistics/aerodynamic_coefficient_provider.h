/**
 * @file
 * @brief EB3.5 generic aerodynamic-coefficient provider boundary.
 *
 * This facility separates the EB3 aerodynamic composition pipeline from any
 * one coefficient model. A provider receives the already-derived Mach number
 * and EB3.2 aerodynamic angles and returns the six general body-axis
 * coefficients accepted by EB3.4 together with advisory applicability
 * metadata.
 *
 * The provider boundary is intentionally dimensionless. Dynamic pressure,
 * reference geometry, dimensional force/moment construction, rigid-body state,
 * environment sampling, and integration remain responsibilities of other
 * accepted BBTC layers.
 *
 * Dispatch is fail-closed and transactional. A non-null caller output is
 * cleared before later validation. Callback output is first produced in local
 * zero-initialized storage, validated completely, and committed to the caller
 * only after the callback result satisfies the accepted EB3.5 contract.
 *
 * Every scalar family is native and independent. Float callbacks and dispatch
 * remain float, double remains double, and long double remains long double.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_COEFFICIENT_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_COEFFICIENT_PROVIDER_H

#include <bbtc/diagnostics.h>
#include <bbtc/external_ballistics/aerodynamic_angles.h>
#include <bbtc/external_ballistics/aerodynamic_coefficients.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Native-float result returned by an aerodynamic-coefficient provider.
 *
 * Coefficients remain dimensionless body-axis quantities. Applicability flags
 * are advisory metadata and do not alter successful API status.
 */
typedef struct bbtc_eb_aerodynamic_coefficient_result_float_t
{
    /** General six-component body-axis aerodynamic coefficients. */
    bbtc_eb_aerodynamic_coefficients_float_t coefficients;

    /** Model-applicability limitations reported for this evaluation. */
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_aerodynamic_coefficient_result_float_t;


/** @brief Native-double aerodynamic-coefficient provider result. */
typedef struct bbtc_eb_aerodynamic_coefficient_result_double_t
{
    bbtc_eb_aerodynamic_coefficients_double_t coefficients;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_aerodynamic_coefficient_result_double_t;


/** @brief Native-long-double aerodynamic-coefficient provider result. */
typedef struct bbtc_eb_aerodynamic_coefficient_result_long_double_t
{
    bbtc_eb_aerodynamic_coefficients_long_double_t coefficients;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_aerodynamic_coefficient_result_long_double_t;


/**
 * @brief Native-float aerodynamic-coefficient callback.
 *
 * @details
 * `context` is caller-owned borrowed storage and may be null when the concrete
 * callback permits it. `aerodynamic_angles` is read-only and must not be
 * retained after return.
 *
 * On callback entry `out_result` is exact zero. A successful callback is
 * responsible for initializing the complete result. The dispatcher validates
 * the successful result before exposing it to the original caller.
 */
typedef bbtc_status_e
(*bbtc_eb_aerodynamic_coefficient_provider_float_fn)(
    const void* context,
    float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_float_t* out_result
);


/** @brief Native-double aerodynamic-coefficient callback. */
typedef bbtc_status_e
(*bbtc_eb_aerodynamic_coefficient_provider_double_fn)(
    const void* context,
    double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_double_t* out_result
);


/** @brief Native-long-double aerodynamic-coefficient callback. */
typedef bbtc_status_e
(*bbtc_eb_aerodynamic_coefficient_provider_long_double_fn)(
    const void* context,
    long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t* out_result
);


/**
 * @brief Native-float generic aerodynamic-coefficient provider descriptor.
 *
 * The descriptor is stored by value by later EB3.5 configuration records.
 * `context` remains borrowed and is never allocated, freed, cloned, or
 * interpreted by BBTC.
 */
typedef struct bbtc_eb_aerodynamic_coefficient_provider_float_t
{
    /** Concrete provider callback. */
    bbtc_eb_aerodynamic_coefficient_provider_float_fn evaluate;

    /** Borrowed callback context; may be null when accepted by the callback. */
    const void* context;
}
bbtc_eb_aerodynamic_coefficient_provider_float_t;


/** @brief Native-double generic aerodynamic-coefficient provider descriptor. */
typedef struct bbtc_eb_aerodynamic_coefficient_provider_double_t
{
    bbtc_eb_aerodynamic_coefficient_provider_double_fn evaluate;
    const void* context;
}
bbtc_eb_aerodynamic_coefficient_provider_double_t;


/**
 * @brief Native-long-double generic aerodynamic-coefficient provider
 *        descriptor.
 */
typedef struct bbtc_eb_aerodynamic_coefficient_provider_long_double_t
{
    bbtc_eb_aerodynamic_coefficient_provider_long_double_fn evaluate;
    const void* context;
}
bbtc_eb_aerodynamic_coefficient_provider_long_double_t;


/**
 * @brief Dispatch one native-float aerodynamic-coefficient request.
 *
 * @details
 * Dispatch validates the request, invokes the callback exactly once for a valid
 * request, validates every successful coefficient and applicability bit, and
 * commits the complete result only after all checks succeed.
 *
 * NaN has global precedence over infinity among Mach, angle of attack, and
 * sideslip. Mach must be nonnegative. Alpha is accepted on the inclusive
 * interval [-pi,+pi], and beta on [-pi/2,+pi/2].
 *
 * On every failure with non-null output, all coefficient fields are exact
 * positive zero and `applicability_flags` is
 * `BBTC_APPLICABILITY_NONE_REPORTED`.
 */
bbtc_status_e
bbtc_eb_aerodynamic_coefficient_provider_evaluate_float(
    const bbtc_eb_aerodynamic_coefficient_provider_float_t* provider,
    float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_float_t* out_result
);


/** @brief Native-double dispatch with identical EB3.5 semantics. */
bbtc_status_e
bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
    const bbtc_eb_aerodynamic_coefficient_provider_double_t* provider,
    double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_double_t* out_result
);


/** @brief Native-long-double dispatch with identical EB3.5 semantics. */
bbtc_status_e
bbtc_eb_aerodynamic_coefficient_provider_evaluate_long_double(
    const bbtc_eb_aerodynamic_coefficient_provider_long_double_t* provider,
    long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t* out_result
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_COEFFICIENT_PROVIDER_H */

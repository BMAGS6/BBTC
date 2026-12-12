/**
 * @file baseline_rotational_damping_model.h
 * @brief EB4.3 baseline body-axis rotational-damping coefficient model.
 *
 * EB4.3 is the first concrete BBTC aerodynamic law that consumes the
 * dimensionless body-rate coordinates introduced by EB4.1 and transported by
 * the EB4.2 body-rate-aware provider boundary.
 *
 * The model is intentionally narrow. It contributes only the three diagonal
 * body-axis damping moments
 *
 *     Delta C_l = C_l_p * p_hat
 *     Delta C_m = C_m_q * q_hat
 *     Delta C_n = C_n_r * r_hat
 *
 * where the already-evaluated EB4.1 coordinates are
 *
 *     p_hat = p_B * d / (2 * V)
 *     q_hat = q_B * d / (2 * V)
 *     r_hat = r_B * d / (2 * V).
 *
 * The force-coefficient contribution is identically zero. Static/base
 * coefficient composition is deliberately not performed here; that remains an
 * EB4.4 responsibility.
 *
 * Derivative values are interpreted in BBTC BODY axes and about the projectile
 * center of mass. Data using another rate normalization, reference length,
 * sign convention, coordinate frame, or moment reference point must be
 * converted by the caller before it is stored in this model.
 *
 * Provenance:
 *
 * - NASA/CR-2012-217475, "Missile Aerodynamics for Ascent and Re-entry",
 *   especially the missile aerodynamic damping model and its use of
 *   p*D/(2V), q*D/(2V), and r*D/(2V);
 * - the accepted BBTC EB4.1 and EB4.3 contracts, which freeze the same
 *   normalization and BBTC BODY-axis interpretation.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_BASELINE_ROTATIONAL_DAMPING_MODEL_H
#define BBTC_EXTERNAL_BALLISTICS_BASELINE_ROTATIONAL_DAMPING_MODEL_H 1

#include <bbtc/external_ballistics/body_rate_aerodynamic_coefficient_provider.h>
#include <bbtc/status.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Native-float EB4.3 baseline rotational-damping model.
 *
 * The first three members are the constant dimensionless derivatives
 * `C_l_p`, `C_m_q`, and `C_n_r`, respectively. Their signs are not restricted:
 * negative values have the ordinary passive-damping interpretation under the
 * frozen BBTC sign convention, while zero or positive values remain valid
 * representations of neutral, unstable, active, fitted, or unusual models.
 *
 * The remaining members describe an inclusive calibration domain. Exceeding a
 * valid calibration bound is advisory and yields
 * `BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN`; it is not by itself an API
 * failure.
 */
typedef struct bbtc_eb_baseline_rotational_damping_model_float_t
{
    /** `C_l_p = partial C_l / partial p_hat`, BODY +X, COM-referenced. */
    float roll_damping_derivative;

    /** `C_m_q = partial C_m / partial q_hat`, BODY +Y, COM-referenced. */
    float pitch_damping_derivative;

    /** `C_n_r = partial C_n / partial r_hat`, BODY +Z, COM-referenced. */
    float yaw_damping_derivative;

    /** Inclusive minimum Mach number represented by the calibration data. */
    float minimum_calibrated_mach;

    /** Inclusive maximum Mach number represented by the calibration data. */
    float maximum_calibrated_mach;

    /** Inclusive maximum total incidence, in radians. */
    float maximum_calibrated_incidence_rad;

    /** Inclusive maximum calibrated `abs(p_hat)`. */
    float maximum_calibrated_absolute_spin_rate_parameter;

    /** Inclusive maximum calibrated `abs(q_hat)`. */
    float maximum_calibrated_absolute_pitch_rate_parameter;

    /** Inclusive maximum calibrated `abs(r_hat)`. */
    float maximum_calibrated_absolute_yaw_rate_parameter;
}
bbtc_eb_baseline_rotational_damping_model_float_t;


/** @brief Native-double equivalent of the EB4.3 model record. */
typedef struct bbtc_eb_baseline_rotational_damping_model_double_t
{
    double roll_damping_derivative;
    double pitch_damping_derivative;
    double yaw_damping_derivative;
    double minimum_calibrated_mach;
    double maximum_calibrated_mach;
    double maximum_calibrated_incidence_rad;
    double maximum_calibrated_absolute_spin_rate_parameter;
    double maximum_calibrated_absolute_pitch_rate_parameter;
    double maximum_calibrated_absolute_yaw_rate_parameter;
}
bbtc_eb_baseline_rotational_damping_model_double_t;


/** @brief Native-long-double equivalent of the EB4.3 model record. */
typedef struct bbtc_eb_baseline_rotational_damping_model_long_double_t
{
    long double roll_damping_derivative;
    long double pitch_damping_derivative;
    long double yaw_damping_derivative;
    long double minimum_calibrated_mach;
    long double maximum_calibrated_mach;
    long double maximum_calibrated_incidence_rad;
    long double maximum_calibrated_absolute_spin_rate_parameter;
    long double maximum_calibrated_absolute_pitch_rate_parameter;
    long double maximum_calibrated_absolute_yaw_rate_parameter;
}
bbtc_eb_baseline_rotational_damping_model_long_double_t;


/**
 * @brief Validate one native-float EB4.3 damping model.
 *
 * @details
 * Validation classifies the complete model deterministically:
 *
 * 1. null pointer -> `BBTC_STATUS_INVALID_ARGUMENT`;
 * 2. any NaN -> `BBTC_STATUS_NAN_INPUT`;
 * 3. otherwise any infinity -> `BBTC_STATUS_NONFINITE_INPUT`;
 * 4. an individually invalid finite calibration bound
 *    -> `BBTC_STATUS_OUTSIDE_DOMAIN`;
 * 5. `maximum_calibrated_mach < minimum_calibrated_mach`
 *    -> `BBTC_STATUS_INCONSISTENT_CONFIGURATION`;
 * 6. otherwise -> `BBTC_STATUS_SUCCESS`.
 *
 * Finite damping derivatives themselves may have any sign and magnitude.
 */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_validate_float(
    const bbtc_eb_baseline_rotational_damping_model_float_t* model
);


/** @brief Native-double model validation with identical EB4.3 semantics. */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_validate_double(
    const bbtc_eb_baseline_rotational_damping_model_double_t* model
);


/** @brief Native-long-double model validation with identical EB4.3 semantics. */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_validate_long_double(
    const bbtc_eb_baseline_rotational_damping_model_long_double_t* model
);


/**
 * @brief Evaluate the native-float EB4.3 damping contribution directly.
 *
 * @details
 * The six numeric request fields are Mach, alpha, beta, p-hat, q-hat, and
 * r-hat. The model does not recompute the dimensionless rates from dimensional
 * angular velocity or speed.
 *
 * On success, all force coefficients are exact positive zero and the three
 * moment coefficients are the diagonal damping contributions. Calibration
 * excursions are reported only through applicability metadata.
 *
 * On every failure with non-null `out_result`, all six coefficients are exact
 * positive zero and applicability is `BBTC_APPLICABILITY_NONE_REPORTED`.
 *
 * Exact-zero rate coordinates or exact-zero matching derivatives are
 * short-circuited to canonical positive zero before multiplication. This both
 * preserves deterministic signed-zero behavior and avoids manufacturing a
 * numerical failure from an algebraically zero contribution.
 *
 * The evaluator borrows its inputs only for the duration of the call, retains
 * no pointer, and mutates no caller-owned input. Storage overlap among input
 * records and the output record is unsupported.
 */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_evaluate_float(
    float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_float_t* dimensionless_body_rates,
    const bbtc_eb_baseline_rotational_damping_model_float_t* model,
    bbtc_eb_aerodynamic_coefficient_result_float_t* out_result
);


/** @brief Native-double direct evaluator with identical EB4.3 semantics. */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_evaluate_double(
    double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_double_t* dimensionless_body_rates,
    const bbtc_eb_baseline_rotational_damping_model_double_t* model,
    bbtc_eb_aerodynamic_coefficient_result_double_t* out_result
);


/** @brief Native-long-double direct evaluator with identical EB4.3 semantics. */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_evaluate_long_double(
    long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* aerodynamic_angles,
    const bbtc_eb_dimensionless_body_rates_long_double_t*
        dimensionless_body_rates,
    const bbtc_eb_baseline_rotational_damping_model_long_double_t* model,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t* out_result
);


/**
 * @brief Bind a native-float EB4.3 model as an EB4.2 body-rate provider.
 *
 * @details
 * Binding validates the model but performs no aerodynamic evaluation. On
 * success the provider borrows the exact `model` address as its context; BBTC
 * does not allocate, clone, own, mutate, or free the model.
 *
 * The exact model object must therefore remain alive and semantically immutable
 * for as long as the provider may be evaluated.
 *
 * When `out_provider` is non-null, every failure leaves it as an all-null
 * descriptor. Storage overlap between `model` and `out_provider` is
 * unsupported.
 */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_provider_bind_float(
    const bbtc_eb_baseline_rotational_damping_model_float_t* model,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t* out_provider
);


/** @brief Native-double provider binding with identical EB4.3 semantics. */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_provider_bind_double(
    const bbtc_eb_baseline_rotational_damping_model_double_t* model,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t* out_provider
);


/** @brief Native-long-double provider binding with identical EB4.3 semantics. */
bbtc_status_e
bbtc_eb_baseline_rotational_damping_model_provider_bind_long_double(
    const bbtc_eb_baseline_rotational_damping_model_long_double_t* model,
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t*
        out_provider
);

#ifdef __cplusplus
    }   /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_BASELINE_ROTATIONAL_DAMPING_MODEL_H */

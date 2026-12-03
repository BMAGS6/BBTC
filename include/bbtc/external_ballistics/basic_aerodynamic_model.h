/**
 * @file
 * @brief EB3.3 basic axisymmetric aerodynamic coefficient model.
 *
 * This public facility converts Mach number plus an already evaluated EB3.2
 * aerodynamic-angle result into dimensionless body-axis force and moment
 * coefficients.
 *
 * The first model is deliberately simple, but its geometry is not merely a
 * small-angle alpha/beta approximation. EB3.3 reconstructs the represented
 * unit relative-flight direction from the frozen EB3.2 angles and evaluates an
 * axisymmetric law about body +X.
 *
 * Axisymmetry does not imply fore-aft symmetry. The basic axial coefficient
 * therefore uses a half-incidence-square coordinate that distinguishes exact
 * forward and exact backward represented flight.
 *
 * Mach is part of the public evaluator boundary from the beginning, but this
 * basic analytic model intentionally uses Mach only to classify calibration
 * applicability. Mach-dependent coefficient curves remain deferred.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_BASIC_AERODYNAMIC_MODEL_H
#define BBTC_EXTERNAL_BALLISTICS_BASIC_AERODYNAMIC_MODEL_H

#include <bbtc/diagnostics.h>
#include <bbtc/external_ballistics/aerodynamic_angles.h>
#include <bbtc/external_ballistics/aerodynamic_coefficients.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Native-float configuration for the EB3.3 basic aerodynamic model.
 *
 * The first four members define the analytic coefficient law. The remaining
 * three members define the inclusive calibration domain used only to report
 * applicability metadata.
 */
typedef struct bbtc_eb_basic_aerodynamic_model_float_t
{
    /**
     * Body-X force coefficient at exact forward represented flight.
     */
    float zero_incidence_axial_force_coefficient;

    /**
     * Difference C_X(backward) - C_X(forward) in this basic model.
     */
    float backward_minus_forward_axial_force_coefficient;

    /**
     * Zero-incidence transverse-force slope, per radian.
     *
     * A positive value makes the basic transverse aerodynamic force oppose the
     * represented transverse projectile-relative-air direction.
     */
    float transverse_force_slope_per_rad;

    /**
     * Zero-incidence transverse-moment slope, per radian.
     *
     * A negative value has the frozen restoring small-incidence pitch/yaw
     * interpretation, but EB3.3 deliberately permits either sign.
     */
    float transverse_moment_slope_per_rad;

    /** Inclusive minimum calibrated Mach number. */
    float minimum_calibrated_mach;

    /** Inclusive maximum calibrated Mach number. */
    float maximum_calibrated_mach;

    /** Inclusive maximum calibrated total incidence, in radians. */
    float maximum_calibrated_incidence_rad;
}
bbtc_eb_basic_aerodynamic_model_float_t;


/**
 * @brief Native-double configuration for the EB3.3 basic aerodynamic model.
 */
typedef struct bbtc_eb_basic_aerodynamic_model_double_t
{
    double zero_incidence_axial_force_coefficient;
    double backward_minus_forward_axial_force_coefficient;
    double transverse_force_slope_per_rad;
    double transverse_moment_slope_per_rad;
    double minimum_calibrated_mach;
    double maximum_calibrated_mach;
    double maximum_calibrated_incidence_rad;
}
bbtc_eb_basic_aerodynamic_model_double_t;


/**
 * @brief Native-long-double configuration for the EB3.3 basic aerodynamic model.
 */
typedef struct bbtc_eb_basic_aerodynamic_model_long_double_t
{
    long double zero_incidence_axial_force_coefficient;
    long double backward_minus_forward_axial_force_coefficient;
    long double transverse_force_slope_per_rad;
    long double transverse_moment_slope_per_rad;
    long double minimum_calibrated_mach;
    long double maximum_calibrated_mach;
    long double maximum_calibrated_incidence_rad;
}
bbtc_eb_basic_aerodynamic_model_long_double_t;


/**
 * @brief Native-float result from the EB3.3 basic aerodynamic model.
 *
 * Applicability metadata is intentionally stored outside the reusable general
 * aerodynamic-coefficient record.
 */
typedef struct bbtc_eb_basic_aerodynamic_result_float_t
{
    /** General six-component body-axis coefficient result. */
    bbtc_eb_aerodynamic_coefficients_float_t coefficients;

    /** Model-applicability limitations reported for this evaluation. */
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_basic_aerodynamic_result_float_t;


/**
 * @brief Native-double result from the EB3.3 basic aerodynamic model.
 */
typedef struct bbtc_eb_basic_aerodynamic_result_double_t
{
    bbtc_eb_aerodynamic_coefficients_double_t coefficients;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_basic_aerodynamic_result_double_t;


/**
 * @brief Native-long-double result from the EB3.3 basic aerodynamic model.
 */
typedef struct bbtc_eb_basic_aerodynamic_result_long_double_t
{
    bbtc_eb_aerodynamic_coefficients_long_double_t coefficients;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_basic_aerodynamic_result_long_double_t;


/**
 * @brief Validate one native-float EB3.3 basic model.
 *
 * Validation distinguishes finite coefficient values from physically coherent
 * calibration bounds. Coefficient parameters themselves may deliberately
 * describe stable, neutral, unstable, passive, or non-passive behavior.
 */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_validate_float(
    const bbtc_eb_basic_aerodynamic_model_float_t* model
);


/** @brief Validate one native-double EB3.3 basic model. */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_validate_double(
    const bbtc_eb_basic_aerodynamic_model_double_t* model
);


/** @brief Validate one native-long-double EB3.3 basic model. */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_validate_long_double(
    const bbtc_eb_basic_aerodynamic_model_long_double_t* model
);


/**
 * @brief Evaluate native-float EB3.3 aerodynamic coefficients.
 *
 * The evaluator is transactional. When `out_result` is nonnull, every failure
 * leaves the complete result at exact zero. Caller-owned angle and model
 * objects are never modified.
 *
 * A mathematically successful evaluation outside the configured calibration
 * domain still returns `BBTC_STATUS_SUCCESS` and sets
 * `BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN`.
 */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_evaluate_float(
    float mach_number,
    const bbtc_eb_aerodynamic_angles_float_t* aerodynamic_angles,
    const bbtc_eb_basic_aerodynamic_model_float_t* model,
    bbtc_eb_basic_aerodynamic_result_float_t* out_result
);


/** @brief Evaluate native-double EB3.3 aerodynamic coefficients. */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_evaluate_double(
    double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* aerodynamic_angles,
    const bbtc_eb_basic_aerodynamic_model_double_t* model,
    bbtc_eb_basic_aerodynamic_result_double_t* out_result
);


/** @brief Evaluate native-long-double EB3.3 aerodynamic coefficients. */
bbtc_status_e
bbtc_eb_basic_aerodynamic_model_evaluate_long_double(
    long double mach_number,
    const bbtc_eb_aerodynamic_angles_long_double_t* aerodynamic_angles,
    const bbtc_eb_basic_aerodynamic_model_long_double_t* model,
    bbtc_eb_basic_aerodynamic_result_long_double_t* out_result
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_BASIC_AERODYNAMIC_MODEL_H */

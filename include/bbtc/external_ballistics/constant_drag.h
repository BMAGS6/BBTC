/**
 * @file
 * @brief EB2.2 constant-drag-coefficient aerodynamic force evaluation.
 *
 * EB2.2 converts one already derived EB2.1 projectile-relative-air record,
 * one strictly positive aerodynamic reference area, and one constant
 * dimensionless drag coefficient into the existing B8 applied force/moment
 * record.
 *
 * The model acts through the projectile center of mass. It therefore produces
 * aerodynamic force in the active BBTC reference/world frame and exactly zero
 * applied moment in the projectile body frame.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_CONSTANT_DRAG_H
#define BBTC_EXTERNAL_BALLISTICS_CONSTANT_DRAG_H

#include <bbtc/external_ballistics/force_moment.h>
#include <bbtc/external_ballistics/relative_air.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Native-float constant-drag model. */
typedef struct bbtc_eb_constant_drag_model_float_t
{
    /** Constant dimensionless drag coefficient. */
    float drag_coefficient;
}
bbtc_eb_constant_drag_model_float_t;

/** @brief Native-double constant-drag model. */
typedef struct bbtc_eb_constant_drag_model_double_t
{
    /** Constant dimensionless drag coefficient. */
    double drag_coefficient;
}
bbtc_eb_constant_drag_model_double_t;

/** @brief Native-long-double constant-drag model. */
typedef struct bbtc_eb_constant_drag_model_long_double_t
{
    /** Constant dimensionless drag coefficient. */
    long double drag_coefficient;
}
bbtc_eb_constant_drag_model_long_double_t;


/**
 * @brief Validate one native-float constant-drag model.
 *
 * Deterministic validation precedence is null, NaN, infinity, then negative
 * coefficient. Finite coefficients greater than or equal to zero are valid.
 *
 * @param model Model record to inspect.
 *
 * @return `BBTC_STATUS_SUCCESS` or the frozen EB2.2 validation status.
 */
bbtc_status_e
bbtc_eb_constant_drag_model_validate_float(
    const bbtc_eb_constant_drag_model_float_t* model
);

/** @brief Native-double constant-drag validation with identical semantics. */
bbtc_status_e
bbtc_eb_constant_drag_model_validate_double(
    const bbtc_eb_constant_drag_model_double_t* model
);

/**
 * @brief Native-long-double constant-drag validation with identical semantics.
 */
bbtc_status_e
bbtc_eb_constant_drag_model_validate_long_double(
    const bbtc_eb_constant_drag_model_long_double_t* model
);


/**
 * @brief Evaluate native-float constant-coefficient drag force.
 *
 * For a positive relative-air direction magnitude:
 *
 * `D = q * C_D * A_ref`
 *
 * `F_drag = -D * v_PA / |v_PA|`
 *
 * A nonnull output is established as the exact all-zero B8 record before
 * validation and remains exact-zero on every failure. Zero coefficient, zero
 * dynamic pressure, zero direction magnitude, and unavoidable final
 * drag-magnitude underflow all produce successful exact-zero B8 output after
 * complete input validation succeeds.
 *
 * @param reference_area_m2 Finite, strictly positive aerodynamic reference
 *        area in square metres.
 * @param model Constant drag-coefficient model.
 * @param relative_air Already derived EB2.1 relative-air record.
 * @param out_force_moment Required B8 destination.
 *
 * @return `BBTC_STATUS_SUCCESS` or the deterministic EB2.2 failure status.
 */
bbtc_status_e
bbtc_eb_constant_drag_evaluate_float(
    float reference_area_m2,
    const bbtc_eb_constant_drag_model_float_t* model,
    const bbtc_eb_relative_air_float_t* relative_air,
    bbtc_eb_force_moment_float_t* out_force_moment
);

/** @brief Native-double constant-drag evaluation with identical semantics. */
bbtc_status_e
bbtc_eb_constant_drag_evaluate_double(
    double reference_area_m2,
    const bbtc_eb_constant_drag_model_double_t* model,
    const bbtc_eb_relative_air_double_t* relative_air,
    bbtc_eb_force_moment_double_t* out_force_moment
);

/**
 * @brief Native-long-double constant-drag evaluation with identical semantics.
 */
bbtc_status_e
bbtc_eb_constant_drag_evaluate_long_double(
    long double reference_area_m2,
    const bbtc_eb_constant_drag_model_long_double_t* model,
    const bbtc_eb_relative_air_long_double_t* relative_air,
    bbtc_eb_force_moment_long_double_t* out_force_moment
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_CONSTANT_DRAG_H */

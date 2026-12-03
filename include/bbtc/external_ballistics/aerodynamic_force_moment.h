/**
 * @file
 * @brief EB3.4 dimensional aerodynamic force/moment evaluation.
 *
 * This public boundary converts one already evaluated general body-axis
 * aerodynamic coefficient record into the existing B8 physical force/moment
 * representation.
 *
 * EB3.4 deliberately performs only two physical operations:
 *
 * 1. dimensionalization of the six body-axis aerodynamic coefficients; and
 * 2. rotation of the resulting aerodynamic force from projectile body axes
 *    into the active BBTC reference frame.
 *
 * The aerodynamic moment remains expressed in canonical projectile body axes
 * about the projectile center of mass, exactly as required by the B8
 * force/moment contract.
 *
 * The frozen dimensionalization is:
 *
 *     F_body = q * S_ref * (C_X, C_Y, C_Z)
 *
 *     M_body = q * S_ref * d_ref * (C_l, C_m, C_n)
 *
 * followed by:
 *
 *     F_reference = R(q_WB) * F_body
 *
 * where q_WB is the active world/reference-from-body orientation.
 *
 * EB3.4 does not sample an environment, derive dynamic pressure, evaluate
 * aerodynamic angles, select a coefficient model, introduce a center of
 * pressure, compose a state-derivative provider, or perform integration.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_FORCE_MOMENT_H
#define BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_FORCE_MOMENT_H

#include <bbtc/external_ballistics/aerodynamic_coefficients.h>
#include <bbtc/external_ballistics/force_moment.h>
#include <bbtc/external_ballistics/quaternion.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Dimensionalize and rotate native-float aerodynamic loads.
 *
 * @details
 * The supplied dynamic pressure must be finite and nonnegative. Reference area
 * and reference diameter must be finite and strictly positive. Every supplied
 * aerodynamic coefficient must be finite.
 *
 * `orientation_world_from_body` is an active Hamilton quaternion using BBTC's
 * `(x, y, z, w)` storage order. It must satisfy the common BBTC orientation
 * acceptance criterion:
 *
 *     abs(norm_squared - 1) <= 64 * FLT_EPSILON
 *
 * An accepted orientation is normalized locally before any nonzero force is
 * rotated. Caller-owned input storage is never modified.
 *
 * A nonnull output is cleared to exact all-positive zero before numeric/domain
 * validation. Every failure therefore remains transactional.
 *
 * Global NaN precedence applies across dynamic pressure, reference geometry,
 * orientation components, and all six aerodynamic coefficients. Infinity is
 * checked only after the complete NaN pass.
 *
 * After complete numeric and domain validation, zero dynamic pressure takes a
 * mandatory exact-zero fast path. No orientation normalization,
 * dimensionalization, or force rotation is then required.
 *
 * For positive dynamic pressure, force and moment products are evaluated with
 * range-aware native arithmetic so an avoidable intermediate overflow or
 * underflow does not reject a representable final body-load component.
 *
 * @param dynamic_pressure_pa Aerodynamic dynamic pressure q, in pascals.
 * @param reference_area_m2 Independent aerodynamic reference area S_ref, m^2.
 * @param reference_diameter_m Independent aerodynamic reference diameter
 *        d_ref, m.
 * @param orientation_world_from_body Active reference-from-body orientation.
 * @param aerodynamic_coefficients General six-component EB3.3 coefficient
 *        record.
 * @param out_force_moment Required B8 destination.
 *
 * @return `BBTC_STATUS_SUCCESS` on a complete result;
 *         `BBTC_STATUS_INVALID_ARGUMENT` for a null required pointer;
 *         `BBTC_STATUS_NAN_INPUT` when any numeric input is NaN;
 *         `BBTC_STATUS_NONFINITE_INPUT` when no NaN exists but an infinity
 *         does;
 *         `BBTC_STATUS_OUTSIDE_DOMAIN` for invalid dynamic pressure, reference
 *         geometry, or orientation domain; or
 *         `BBTC_STATUS_NUMERICAL_FAILURE` when otherwise valid finite inputs
 *         cannot produce finite representable required output.
 */
bbtc_status_e
bbtc_eb_aerodynamic_force_moment_evaluate_float(
    float dynamic_pressure_pa,
    float reference_area_m2,
    float reference_diameter_m,
    const bbtc_eb_quat_float_t* orientation_world_from_body,
    const bbtc_eb_aerodynamic_coefficients_float_t* aerodynamic_coefficients,
    bbtc_eb_force_moment_float_t* out_force_moment
);


/**
 * @brief Native-double EB3.4 evaluation with identical physical semantics.
 *
 * All dimensionalization, validation, normalization, and rotation arithmetic
 * remains native `double`.
 */
bbtc_status_e
bbtc_eb_aerodynamic_force_moment_evaluate_double(
    double dynamic_pressure_pa,
    double reference_area_m2,
    double reference_diameter_m,
    const bbtc_eb_quat_double_t* orientation_world_from_body,
    const bbtc_eb_aerodynamic_coefficients_double_t* aerodynamic_coefficients,
    bbtc_eb_force_moment_double_t* out_force_moment
);


/**
 * @brief Native-long-double EB3.4 evaluation with identical physical semantics.
 *
 * No operation in this family is routed through `double`.
 */
bbtc_status_e
bbtc_eb_aerodynamic_force_moment_evaluate_long_double(
    long double dynamic_pressure_pa,
    long double reference_area_m2,
    long double reference_diameter_m,
    const bbtc_eb_quat_long_double_t* orientation_world_from_body,
    const bbtc_eb_aerodynamic_coefficients_long_double_t*
        aerodynamic_coefficients,
    bbtc_eb_force_moment_long_double_t* out_force_moment
);

#ifdef __cplusplus
}   /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_FORCE_MOMENT_H */

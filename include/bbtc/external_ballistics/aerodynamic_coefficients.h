/**
 * @file
 * @brief General dimensionless body-axis aerodynamic coefficient records.
 *
 * EB3.3 introduces a six-component coefficient representation that is more
 * general than the first concrete aerodynamic model that produces it.
 *
 * BBTC uses canonical projectile body axes:
 *
 *     +X = forward / nose
 *     +Y = body-right
 *     +Z = body-down
 *
 * The three force coefficients therefore correspond to body +X, +Y, and +Z.
 * The three moment coefficients follow the right-hand rule about those same
 * body axes.
 *
 * EB3.3 does not dimensionalize these values. A later EB3.4 checkpoint will
 * apply the frozen normalizations:
 *
 *     F_body = q * S_ref * (C_X, C_Y, C_Z)
 *
 * and:
 *
 *     M_body = q * S_ref * d_ref * (C_l, C_m, C_n)
 *
 * where q is dynamic pressure, S_ref is the projectile reference area, and
 * d_ref is the independently supplied projectile reference diameter.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_COEFFICIENTS_H
#define BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_COEFFICIENTS_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Native-float body-axis aerodynamic coefficient result.
 *
 * All members are dimensionless. The declaration order is part of the
 * accepted EB3.3 public contract.
 */
typedef struct bbtc_eb_aerodynamic_coefficients_float_t
{
    /** Body +X aerodynamic force coefficient C_X. */
    float force_x_coefficient;

    /** Body +Y aerodynamic force coefficient C_Y. */
    float force_y_coefficient;

    /** Body +Z aerodynamic force coefficient C_Z. */
    float force_z_coefficient;

    /** Positive-right-hand-rule moment coefficient C_l about body +X. */
    float roll_moment_coefficient;

    /** Positive-right-hand-rule moment coefficient C_m about body +Y. */
    float pitch_moment_coefficient;

    /** Positive-right-hand-rule moment coefficient C_n about body +Z. */
    float yaw_moment_coefficient;
}
bbtc_eb_aerodynamic_coefficients_float_t;


/**
 * @brief Native-double body-axis aerodynamic coefficient result.
 *
 * Semantics and field order are identical to the native-float family while all
 * coefficient storage remains native `double`.
 */
typedef struct bbtc_eb_aerodynamic_coefficients_double_t
{
    /** Body +X aerodynamic force coefficient C_X. */
    double force_x_coefficient;

    /** Body +Y aerodynamic force coefficient C_Y. */
    double force_y_coefficient;

    /** Body +Z aerodynamic force coefficient C_Z. */
    double force_z_coefficient;

    /** Positive-right-hand-rule moment coefficient C_l about body +X. */
    double roll_moment_coefficient;

    /** Positive-right-hand-rule moment coefficient C_m about body +Y. */
    double pitch_moment_coefficient;

    /** Positive-right-hand-rule moment coefficient C_n about body +Z. */
    double yaw_moment_coefficient;
}
bbtc_eb_aerodynamic_coefficients_double_t;


/**
 * @brief Native-long-double body-axis aerodynamic coefficient result.
 *
 * Semantics and field order are identical to the other precision families
 * while all coefficient storage remains native `long double`.
 */
typedef struct bbtc_eb_aerodynamic_coefficients_long_double_t
{
    /** Body +X aerodynamic force coefficient C_X. */
    long double force_x_coefficient;

    /** Body +Y aerodynamic force coefficient C_Y. */
    long double force_y_coefficient;

    /** Body +Z aerodynamic force coefficient C_Z. */
    long double force_z_coefficient;

    /** Positive-right-hand-rule moment coefficient C_l about body +X. */
    long double roll_moment_coefficient;

    /** Positive-right-hand-rule moment coefficient C_m about body +Y. */
    long double pitch_moment_coefficient;

    /** Positive-right-hand-rule moment coefficient C_n about body +Z. */
    long double yaw_moment_coefficient;
}
bbtc_eb_aerodynamic_coefficients_long_double_t;

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_COEFFICIENTS_H */

/**
 * @file dimensionless_body_rates.h
 * @brief EB4.1 dimensionless projectile body-rate kinematics.
 *
 * EB4.1 exposes the conventional nondimensional body-angular-rate coordinates
 *
 *     p_hat = p_B * d / (2 * V)
 *     q_hat = q_B * d / (2 * V)
 *     r_hat = r_B * d / (2 * V)
 *
 * where `(p_B, q_B, r_B)` is the projectile body angular velocity, `d` is the
 * existing BBTC aerodynamic reference diameter, and `V` is projectile speed
 * relative to the surrounding air.
 *
 * The evaluator is intentionally only a kinematic primitive. It does not add
 * aerodynamic damping, Magnus effects, a second spin state, or any synthetic
 * gyroscopic force/moment. Ordinary rigid-body gyroscopic coupling already
 * belongs to the sealed EB1.1 Euler equations.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_DIMENSIONLESS_BODY_RATES_H
#define BBTC_EXTERNAL_BALLISTICS_DIMENSIONLESS_BODY_RATES_H 1

#include <bbtc/external_ballistics/vector.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Native-float dimensionless body-angular-rate result.
 *
 * Body axes use the canonical BBTC convention:
 *
 *     +X = forward
 *     +Y = right
 *     +Z = down
 *
 * Therefore `spin_rate_parameter` corresponds to body `p_B` about +X,
 * `pitch_rate_parameter` to `q_B` about +Y, and `yaw_rate_parameter` to `r_B`
 * about +Z.
 */
typedef struct bbtc_eb_dimensionless_body_rates_float_t
{
    /** Dimensionless longitudinal-spin rate `p_B * d / (2 * V)`. */
    float spin_rate_parameter;

    /** Dimensionless body pitch-rate coordinate `q_B * d / (2 * V)`. */
    float pitch_rate_parameter;

    /** Dimensionless body yaw-rate coordinate `r_B * d / (2 * V)`. */
    float yaw_rate_parameter;
}
bbtc_eb_dimensionless_body_rates_float_t;


/** @brief Native-double dimensionless body-angular-rate result. */
typedef struct bbtc_eb_dimensionless_body_rates_double_t
{
    /** Dimensionless longitudinal-spin rate `p_B * d / (2 * V)`. */
    double spin_rate_parameter;

    /** Dimensionless body pitch-rate coordinate `q_B * d / (2 * V)`. */
    double pitch_rate_parameter;

    /** Dimensionless body yaw-rate coordinate `r_B * d / (2 * V)`. */
    double yaw_rate_parameter;
}
bbtc_eb_dimensionless_body_rates_double_t;


/** @brief Native-long-double dimensionless body-angular-rate result. */
typedef struct bbtc_eb_dimensionless_body_rates_long_double_t
{
    /** Dimensionless longitudinal-spin rate `p_B * d / (2 * V)`. */
    long double spin_rate_parameter;

    /** Dimensionless body pitch-rate coordinate `q_B * d / (2 * V)`. */
    long double pitch_rate_parameter;

    /** Dimensionless body yaw-rate coordinate `r_B * d / (2 * V)`. */
    long double yaw_rate_parameter;
}
bbtc_eb_dimensionless_body_rates_long_double_t;


/**
 * @brief Evaluate native-float EB4.1 dimensionless body-rate coordinates.
 *
 * @details
 * The body-angular-velocity vector is expressed in BBTC body axes in radians
 * per second. `reference_diameter_m` is the existing projectile aerodynamic
 * reference diameter in metres. `projectile_relative_to_air_speed_m_per_s`
 * is the already-derived translational projectile-relative-air speed `V`.
 *
 * The successful result is:
 *
 *     spin_rate_parameter  = omega_x * d / (2 * V)
 *     pitch_rate_parameter = omega_y * d / (2 * V)
 *     yaw_rate_parameter   = omega_z * d / (2 * V)
 *
 * `V` must be finite and strictly positive. Exact zero speed is outside this
 * coordinate's mathematical domain; it is not interpreted here as a universal
 * statement that every possible rotational aerodynamic effect must vanish.
 *
 * Diameter must likewise be finite and strictly positive. Angular-rate
 * components may be positive, negative, or exactly zero, but must be finite.
 *
 * The implementation is required to be range-aware. A representable final
 * result must not be lost merely because a naive `omega * d`, `2 * V`, or
 * `d / (2 * V)` intermediate would overflow or underflow.
 *
 * Every mathematically zero successful result is canonical positive zero.
 * Unavoidable final underflow to positive zero is permitted. A genuinely
 * unrepresentable final overflow fails with `BBTC_STATUS_NUMERICAL_FAILURE`.
 *
 * Diagnostic precedence is:
 *
 * 1. invalid required pointer;
 * 2. any caller NaN;
 * 3. otherwise any caller infinity;
 * 4. finite nonpositive diameter or speed;
 * 5. generated numerical failure.
 *
 * A nonnull output is exact all-positive-zero on every failure. Input and
 * output storage are contractually independent; arbitrary overlap is not a
 * supported calling convention.
 *
 * @param angular_velocity_body_rad_per_s Finite `(p_B, q_B, r_B)` body rate.
 * @param reference_diameter_m Finite strictly positive reference diameter.
 * @param projectile_relative_to_air_speed_m_per_s Finite strictly positive
 *        translational relative-air speed.
 * @param out_rates Required destination for the complete result.
 *
 * @return `BBTC_STATUS_SUCCESS` on success, or the deterministic EB4.1
 *         diagnostic status described above.
 */
bbtc_status_e
bbtc_eb_dimensionless_body_rates_evaluate_float(
    const bbtc_eb_vec3_float_t* angular_velocity_body_rad_per_s,
    float reference_diameter_m,
    float projectile_relative_to_air_speed_m_per_s,
    bbtc_eb_dimensionless_body_rates_float_t* out_rates
);


/** @brief Native-double evaluator with identical EB4.1 semantics. */
bbtc_status_e
bbtc_eb_dimensionless_body_rates_evaluate_double(
    const bbtc_eb_vec3_double_t* angular_velocity_body_rad_per_s,
    double reference_diameter_m,
    double projectile_relative_to_air_speed_m_per_s,
    bbtc_eb_dimensionless_body_rates_double_t* out_rates
);


/** @brief Native-long-double evaluator with identical EB4.1 semantics. */
bbtc_status_e
bbtc_eb_dimensionless_body_rates_evaluate_long_double(
    const bbtc_eb_vec3_long_double_t* angular_velocity_body_rad_per_s,
    long double reference_diameter_m,
    long double projectile_relative_to_air_speed_m_per_s,
    bbtc_eb_dimensionless_body_rates_long_double_t* out_rates
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_DIMENSIONLESS_BODY_RATES_H */

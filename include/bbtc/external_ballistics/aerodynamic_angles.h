/**
 * @file
 * @brief Aerodynamic-angle kinematics from body-frame relative-air velocity.
 *
 * EB3.2 converts the already established EB3.1 body-frame
 * projectile-relative-air velocity into conventional angle of attack and
 * sideslip angle.
 *
 * The consumed vector retains the frozen EB2.1/EB3.1 sign convention:
 *
 *     v_PA = v_P - v_A
 *
 * and is expressed in BBTC's canonical projectile body axes:
 *
 *     +X = forward / nose
 *     +Y = body-right
 *     +Z = body-down
 *
 * This facility is deliberately kinematic. It does not evaluate aerodynamic
 * coefficients, forces, moments, wind axes, Mach-dependent behavior, or
 * trajectory integration.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_ANGLES_H
#define BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_ANGLES_H

#include <bbtc/external_ballistics/vector.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Native-float aerodynamic-angle result.
 *
 * Both members are expressed in radians. Angle of attack follows the body X-Z
 * projection of projectile-relative-air velocity. Sideslip follows the body
 * +Y component relative to the X-Z projection.
 */
typedef struct bbtc_eb_aerodynamic_angles_float_t
{
    /** Aerodynamic angle of attack, in radians. */
    float angle_of_attack_rad;

    /** Aerodynamic sideslip angle, in radians. */
    float sideslip_angle_rad;
}
bbtc_eb_aerodynamic_angles_float_t;


/**
 * @brief Native-double aerodynamic-angle result.
 *
 * Semantics are identical to `bbtc_eb_aerodynamic_angles_float_t` while all
 * storage and generated arithmetic remain native `double`.
 */
typedef struct bbtc_eb_aerodynamic_angles_double_t
{
    /** Aerodynamic angle of attack, in radians. */
    double angle_of_attack_rad;

    /** Aerodynamic sideslip angle, in radians. */
    double sideslip_angle_rad;
}
bbtc_eb_aerodynamic_angles_double_t;


/**
 * @brief Native-long-double aerodynamic-angle result.
 *
 * Semantics are identical to the other EB3.2 result families while all storage
 * and generated arithmetic remain native `long double`.
 */
typedef struct bbtc_eb_aerodynamic_angles_long_double_t
{
    /** Aerodynamic angle of attack, in radians. */
    long double angle_of_attack_rad;

    /** Aerodynamic sideslip angle, in radians. */
    long double sideslip_angle_rad;
}
bbtc_eb_aerodynamic_angles_long_double_t;


/**
 * @brief Evaluate native-float angle of attack and sideslip.
 *
 * For body-frame projectile-relative-air velocity `(u, v, w)`, the physical
 * definitions are:
 *
 *     alpha = atan2(w, u)
 *     beta  = atan2(v, hypot(u, w))
 *
 * The implementation evaluates sideslip through the robust scaled-ratio
 * procedure frozen by the EB3.2 contract, so a mathematically overflowing
 * unscaled X-Z projection does not cause false numerical failure.
 *
 * Exact zero relative-air velocity and nonzero pure-lateral velocity are
 * outside the EB3.2 angle domain because angle of attack is undefined there.
 *
 * A nonnull output is cleared before validation and remains exact-zero on every
 * failure. NaN has precedence over infinity across the complete input vector.
 *
 * @param projectile_relative_to_air_velocity_body_m_per_s Finite EB3.1-sign
 *        projectile-relative-air velocity expressed in canonical BBTC body
 *        axes.
 * @param out_aerodynamic_angles Required output destination.
 *
 * @return `BBTC_STATUS_SUCCESS` on a complete finite result, otherwise the
 *         deterministic EB3.2 validation or numerical status.
 */
bbtc_status_e
bbtc_eb_aerodynamic_angles_evaluate_float(
    const bbtc_eb_vec3_float_t*
        projectile_relative_to_air_velocity_body_m_per_s,
    bbtc_eb_aerodynamic_angles_float_t* out_aerodynamic_angles
);


/**
 * @brief Evaluate native-double angle of attack and sideslip.
 *
 * Physical, diagnostic, degeneracy, branch-cut, and transactional semantics
 * are identical to `bbtc_eb_aerodynamic_angles_evaluate_float`.
 */
bbtc_status_e
bbtc_eb_aerodynamic_angles_evaluate_double(
    const bbtc_eb_vec3_double_t*
        projectile_relative_to_air_velocity_body_m_per_s,
    bbtc_eb_aerodynamic_angles_double_t* out_aerodynamic_angles
);


/**
 * @brief Evaluate native-long-double angle of attack and sideslip.
 *
 * Physical, diagnostic, degeneracy, branch-cut, and transactional semantics
 * are identical to the other precision families while all arithmetic remains
 * native `long double`.
 */
bbtc_status_e
bbtc_eb_aerodynamic_angles_evaluate_long_double(
    const bbtc_eb_vec3_long_double_t*
        projectile_relative_to_air_velocity_body_m_per_s,
    bbtc_eb_aerodynamic_angles_long_double_t* out_aerodynamic_angles
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_AERODYNAMIC_ANGLES_H */

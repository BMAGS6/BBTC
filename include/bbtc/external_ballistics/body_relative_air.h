/**
 * @file
 * @brief Body-frame projectile-relative-air kinematics for external ballistics.
 *
 * EB3.1 transforms the already defined projectile-relative-air velocity from
 * the active BBTC world/reference frame into the canonical projectile body
 * frame.
 *
 * The input relative-air vector retains the EB2.1 sign convention:
 *
 *     v_PA_W = v_PW - v_AW
 *
 * The transformation changes coordinates only. It does not define angle of
 * attack, sideslip, aerodynamic coefficients, aerodynamic forces or moments,
 * wind axes, or any provider/integration behavior.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_BODY_RELATIVE_AIR_H
#define BBTC_EXTERNAL_BALLISTICS_BODY_RELATIVE_AIR_H

#include <bbtc/external_ballistics/quaternion.h>
#include <bbtc/external_ballistics/vector.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Transform native-float projectile-relative-air velocity to body axes.
 *
 * `orientation_world_from_body` uses BBTC's active right-handed Hamilton
 * world/reference-from-body convention. The orientation must already satisfy
 * the B2 near-unit acceptance criterion. A locally normalized copy is used for
 * the inverse world-to-body rotation; caller-owned input is never modified.
 *
 * Exact aliasing between the relative-air input vector and output vector is
 * supported.
 *
 * @param orientation_world_from_body Valid near-unit BBTC projectile
 *        orientation.
 * @param projectile_relative_to_air_velocity_world_m_per_s Finite EB2.1-sign
 *        relative-air vector expressed in active world/reference axes.
 * @param out_projectile_relative_to_air_velocity_body_m_per_s Required
 *        destination expressed in BBTC +X-forward, +Y-right, +Z-down body axes.
 *
 * @return `BBTC_STATUS_SUCCESS` on success, otherwise the deterministic EB3.1
 *         validation or numerical-failure status.
 */
bbtc_status_e
bbtc_eb_body_relative_air_evaluate_float(
    const bbtc_eb_quat_float_t* orientation_world_from_body,
    const bbtc_eb_vec3_float_t*
        projectile_relative_to_air_velocity_world_m_per_s,
    bbtc_eb_vec3_float_t*
        out_projectile_relative_to_air_velocity_body_m_per_s
);


/**
 * @brief Native-double body-frame relative-air transformation.
 *
 * Semantics are identical to
 * `bbtc_eb_body_relative_air_evaluate_float`.
 */
bbtc_status_e
bbtc_eb_body_relative_air_evaluate_double(
    const bbtc_eb_quat_double_t* orientation_world_from_body,
    const bbtc_eb_vec3_double_t*
        projectile_relative_to_air_velocity_world_m_per_s,
    bbtc_eb_vec3_double_t*
        out_projectile_relative_to_air_velocity_body_m_per_s
);


/**
 * @brief Native-long-double body-frame relative-air transformation.
 *
 * Semantics are identical to the other precision families while all storage
 * and arithmetic remain native `long double`.
 */
bbtc_status_e
bbtc_eb_body_relative_air_evaluate_long_double(
    const bbtc_eb_quat_long_double_t* orientation_world_from_body,
    const bbtc_eb_vec3_long_double_t*
        projectile_relative_to_air_velocity_world_m_per_s,
    bbtc_eb_vec3_long_double_t*
        out_projectile_relative_to_air_velocity_body_m_per_s
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_BODY_RELATIVE_AIR_H */

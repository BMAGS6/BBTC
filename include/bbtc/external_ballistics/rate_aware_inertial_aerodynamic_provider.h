/**
 * @file rate_aware_inertial_aerodynamic_provider.h
 * @brief EB4.5 rate-aware inertial aerodynamic derivative composition.
 *
 * EB4.5 is the rate-aware sibling of sealed EB3.5. It leaves EB3.5 unchanged
 * and inserts the sealed EB4.1 dimensionless body-rate coordinates and EB4.2
 * body-rate-aware coefficient provider into the complete inertial path:
 *
 * B2 -> B7 -> B5 -> EB2.1 -> EB3.1 -> EB3.2 -> EB4.1 -> EB4.2
 *    -> EB3.4 -> B8 load composition -> EB1.1 derivative.
 *
 * No aerodynamic law, rate normalization, dimensionalization law, or rigid-body
 * equation is duplicated here.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_RATE_AWARE_INERTIAL_AERODYNAMIC_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_RATE_AWARE_INERTIAL_AERODYNAMIC_PROVIDER_H 1

#include <bbtc/diagnostics.h>
#include <bbtc/external_ballistics/body_rate_aerodynamic_coefficient_provider.h>
#include <bbtc/external_ballistics/environment_provider.h>
#include <bbtc/external_ballistics/force_moment.h>
#include <bbtc/external_ballistics/projectile.h>
#include <bbtc/external_ballistics/reference_frame_provider.h>
#include <bbtc/external_ballistics/state.h>
#include <bbtc/external_ballistics/state_derivative.h>
#include <bbtc/external_ballistics/state_derivative_provider.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Native-float EB4.5 configuration.
 *
 * Value records and provider descriptors are stored by value. Opaque contexts
 * reached through provider descriptors remain borrowed caller-owned storage.
 */
typedef struct bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_float_t
{
    bbtc_eb_projectile_properties_float_t projectile;
    bbtc_eb_force_moment_float_t constant_force_moment;
    bbtc_eb_reference_frame_provider_float_t reference_frame_provider;
    bbtc_eb_environment_provider_float_t environment_provider;
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_float_t
        body_rate_aerodynamic_coefficient_provider;
}
bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_float_t;

/** @brief Native-double EB4.5 configuration. */
typedef struct bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_double_t
{
    bbtc_eb_projectile_properties_double_t projectile;
    bbtc_eb_force_moment_double_t constant_force_moment;
    bbtc_eb_reference_frame_provider_double_t reference_frame_provider;
    bbtc_eb_environment_provider_double_t environment_provider;
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_double_t
        body_rate_aerodynamic_coefficient_provider;
}
bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_double_t;

/** @brief Native-long-double EB4.5 configuration. */
typedef struct
    bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_long_double_t
{
    bbtc_eb_projectile_properties_long_double_t projectile;
    bbtc_eb_force_moment_long_double_t constant_force_moment;
    bbtc_eb_reference_frame_provider_long_double_t reference_frame_provider;
    bbtc_eb_environment_provider_long_double_t environment_provider;
    bbtc_eb_body_rate_aerodynamic_coefficient_provider_long_double_t
        body_rate_aerodynamic_coefficient_provider;
}
bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_long_double_t;

/**
 * @brief Native-float direct result.
 *
 * Applicability comes from a successful positive-flow EB4.2 coefficient
 * evaluation. Structural-zero paths report no applicability.
 */
typedef struct bbtc_eb_rate_aware_inertial_aerodynamic_result_float_t
{
    bbtc_eb_rigid_body_state_derivative_float_t derivative;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_rate_aware_inertial_aerodynamic_result_float_t;

/** @brief Native-double direct result. */
typedef struct bbtc_eb_rate_aware_inertial_aerodynamic_result_double_t
{
    bbtc_eb_rigid_body_state_derivative_double_t derivative;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_rate_aware_inertial_aerodynamic_result_double_t;

/** @brief Native-long-double direct result. */
typedef struct bbtc_eb_rate_aware_inertial_aerodynamic_result_long_double_t
{
    bbtc_eb_rigid_body_state_derivative_long_double_t derivative;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_rate_aware_inertial_aerodynamic_result_long_double_t;

/**
 * @brief Validate a native-float EB4.5 configuration without provider calls.
 *
 * Precedence is projectile, constant B8 load, B7 callback, B5 callback, then
 * EB4.2 callback. Provider contexts may be null at this structural boundary.
 */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_float(
    const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_float_t*
        config
);

/** @brief Native-double configuration validation. */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_double(
    const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_double_t*
        config
);

/** @brief Native-long-double configuration validation. */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_long_double(
    const
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_long_double_t*
        config
);

/**
 * @brief Evaluate one native-float complete rate-aware inertial derivative.
 *
 * With nonnull output, every failure leaves derivative and applicability at
 * exact zero. B7 is sampled before B5. For rho > 0 and V > 0, ordering is
 * EB3.1 -> EB3.2 -> EB4.1 -> EB4.2 -> EB3.4.
 *
 * Zero density is aerodynamic vacuum and skips those stages. For rho > 0 and
 * V == 0, zero body rotation is a successful structural-zero aerodynamic case;
 * nonzero body rotation returns BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION because
 * EB4.1 is undefined at zero translational speed and pure-rotation aerodynamics
 * are not represented by the current model.
 *
 * Represented q == 0 alone is not a structural-zero selector when rho,V > 0.
 */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_float(
    const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_float_t*
        config,
    const bbtc_eb_rigid_body_state_float_t* state,
    bbtc_eb_rate_aware_inertial_aerodynamic_result_float_t* out_result
);

/** @brief Native-double direct evaluation. */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_double(
    const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_double_t*
        config,
    const bbtc_eb_rigid_body_state_double_t* state,
    bbtc_eb_rate_aware_inertial_aerodynamic_result_double_t* out_result
);

/** @brief Native-long-double direct evaluation. */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_long_double(
    const
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_long_double_t*
        config,
    const bbtc_eb_rigid_body_state_long_double_t* state,
    bbtc_eb_rate_aware_inertial_aerodynamic_result_long_double_t* out_result
);

/**
 * @brief Bind native-float EB4.5 configuration to generic B10.
 *
 * The exact configuration address is borrowed as provider context. Binding
 * invokes no nested provider. Successful applicability metadata is intentionally
 * unavailable through B10; EB4.5-owned unsupported conditions remain failures.
 */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_float(
    const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_float_t*
        config,
    bbtc_eb_state_derivative_provider_float_t* out_provider
);

/** @brief Native-double B10 binding. */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_double(
    const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_double_t*
        config,
    bbtc_eb_state_derivative_provider_double_t* out_provider
);

/** @brief Native-long-double B10 binding. */
bbtc_status_e
bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_long_double(
    const
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_long_double_t*
        config,
    bbtc_eb_state_derivative_provider_long_double_t* out_provider
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_RATE_AWARE_INERTIAL_AERODYNAMIC_PROVIDER_H */

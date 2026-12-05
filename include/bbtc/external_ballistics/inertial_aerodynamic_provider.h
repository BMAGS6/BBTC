/**
 * @file
 * @brief EB3.5 inertial aerodynamic derivative-provider composition.
 *
 * This facility composes the accepted external-ballistics layers into one
 * complete inertial six-degree-of-freedom aerodynamic derivative evaluation:
 *
 *     B2 rigid-body state
 *       -> B7 reference-frame provider
 *       -> B5 environment provider
 *       -> EB2.1 projectile-relative air
 *       -> EB3.1 body-relative air
 *       -> EB3.2 aerodynamic angles
 *       -> EB3.5 aerodynamic-coefficient provider
 *       -> EB3.4 dimensional aerodynamic force/moment
 *       -> B8 constant + aerodynamic load composition
 *       -> EB1.1 inertial rigid-body derivative
 *
 * The composition layer introduces no new aerodynamic coefficient law and no
 * non-inertial reference-frame dynamics. Reference frames with nonzero origin
 * acceleration, angular velocity, or angular acceleration remain outside EB3.5
 * and are rejected before environment sampling.
 *
 * A structural zero-aerodynamic-load path exists for exact zero air density or
 * exact zero projectile-relative-air speed. Those cases deliberately skip
 * EB3.1, EB3.2, coefficient evaluation, and EB3.4 while still retaining
 * constant physical force/moment and gravitational acceleration.
 *
 * Stored dynamic pressure alone does not select that fast path. Positive
 * density and positive relative speed continue through the aerodynamic model
 * even when native dynamic-pressure underflow produces represented q == 0.
 * This preserves coefficient-provider applicability metadata.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_INERTIAL_AERODYNAMIC_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_INERTIAL_AERODYNAMIC_PROVIDER_H

#include <bbtc/diagnostics.h>
#include <bbtc/external_ballistics/aerodynamic_coefficient_provider.h>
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
 * @brief Native-float EB3.5 inertial aerodynamic configuration.
 *
 * All value records and provider descriptors are stored by value. Provider
 * contexts nested inside the descriptors remain borrowed caller-owned storage.
 */
typedef struct bbtc_eb_inertial_aerodynamic_provider_config_float_t
{
    /** Rigid-projectile physical properties stored by value. */
    bbtc_eb_projectile_properties_float_t projectile;

    /** Constant physical B8 load stored by value. */
    bbtc_eb_force_moment_float_t constant_force_moment;

    /** B7 reference-frame descriptor stored by value. */
    bbtc_eb_reference_frame_provider_float_t reference_frame_provider;

    /** B5 environment descriptor stored by value. */
    bbtc_eb_environment_provider_float_t environment_provider;

    /** Dimensionless aerodynamic-coefficient descriptor stored by value. */
    bbtc_eb_aerodynamic_coefficient_provider_float_t
        aerodynamic_coefficient_provider;
}
bbtc_eb_inertial_aerodynamic_provider_config_float_t;


/** @brief Native-double EB3.5 inertial aerodynamic configuration. */
typedef struct bbtc_eb_inertial_aerodynamic_provider_config_double_t
{
    bbtc_eb_projectile_properties_double_t projectile;
    bbtc_eb_force_moment_double_t constant_force_moment;
    bbtc_eb_reference_frame_provider_double_t reference_frame_provider;
    bbtc_eb_environment_provider_double_t environment_provider;
    bbtc_eb_aerodynamic_coefficient_provider_double_t
        aerodynamic_coefficient_provider;
}
bbtc_eb_inertial_aerodynamic_provider_config_double_t;


/** @brief Native-long-double EB3.5 inertial aerodynamic configuration. */
typedef struct bbtc_eb_inertial_aerodynamic_provider_config_long_double_t
{
    bbtc_eb_projectile_properties_long_double_t projectile;
    bbtc_eb_force_moment_long_double_t constant_force_moment;
    bbtc_eb_reference_frame_provider_long_double_t reference_frame_provider;
    bbtc_eb_environment_provider_long_double_t environment_provider;
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t
        aerodynamic_coefficient_provider;
}
bbtc_eb_inertial_aerodynamic_provider_config_long_double_t;


/**
 * @brief Native-float direct EB3.5 composition result.
 *
 * The derivative is the complete B9 rigid-body derivative. Applicability flags
 * belong solely to the aerodynamic coefficient evaluation that contributed to
 * this result. Structural zero-load paths report no applicability flags because
 * the coefficient provider is not invoked.
 */
typedef struct bbtc_eb_inertial_aerodynamic_result_float_t
{
    bbtc_eb_rigid_body_state_derivative_float_t derivative;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_inertial_aerodynamic_result_float_t;


/** @brief Native-double direct EB3.5 composition result. */
typedef struct bbtc_eb_inertial_aerodynamic_result_double_t
{
    bbtc_eb_rigid_body_state_derivative_double_t derivative;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_inertial_aerodynamic_result_double_t;


/** @brief Native-long-double direct EB3.5 composition result. */
typedef struct bbtc_eb_inertial_aerodynamic_result_long_double_t
{
    bbtc_eb_rigid_body_state_derivative_long_double_t derivative;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_inertial_aerodynamic_result_long_double_t;


/**
 * @brief Validate a native-float EB3.5 configuration without invoking providers.
 *
 * Validation order is projectile, constant B8 load, B7 callback presence, B5
 * callback presence, then aerodynamic-coefficient callback presence. Nested
 * provider contexts may be null.
 */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_provider_config_validate_float(
    const bbtc_eb_inertial_aerodynamic_provider_config_float_t* config
);


/** @brief Native-double configuration validation. */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_provider_config_validate_double(
    const bbtc_eb_inertial_aerodynamic_provider_config_double_t* config
);


/** @brief Native-long-double configuration validation. */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_provider_config_validate_long_double(
    const bbtc_eb_inertial_aerodynamic_provider_config_long_double_t* config
);


/**
 * @brief Evaluate one native-float complete inertial aerodynamic derivative.
 *
 * The function is transactional. When `out_result` is non-null, every failure
 * leaves the complete derivative and applicability mask at exact zero.
 *
 * B7 is sampled exactly once before B5. Non-inertial B7 samples are rejected
 * before B5 is invoked. Every downstream stage is entered only after all
 * preceding required stages succeed.
 */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_evaluate_float(
    const bbtc_eb_inertial_aerodynamic_provider_config_float_t* config,
    const bbtc_eb_rigid_body_state_float_t* state,
    bbtc_eb_inertial_aerodynamic_result_float_t* out_result
);


/** @brief Native-double complete inertial aerodynamic evaluation. */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_evaluate_double(
    const bbtc_eb_inertial_aerodynamic_provider_config_double_t* config,
    const bbtc_eb_rigid_body_state_double_t* state,
    bbtc_eb_inertial_aerodynamic_result_double_t* out_result
);


/** @brief Native-long-double complete inertial aerodynamic evaluation. */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_evaluate_long_double(
    const bbtc_eb_inertial_aerodynamic_provider_config_long_double_t* config,
    const bbtc_eb_rigid_body_state_long_double_t* state,
    bbtc_eb_inertial_aerodynamic_result_long_double_t* out_result
);


/**
 * @brief Bind native-float EB3.5 composition to the generic B10 interface.
 *
 * The configuration is borrowed. Binding validates configuration without
 * invoking any nested provider. On any failure with non-null `out_provider`,
 * the B10 descriptor remains all-null.
 *
 * B10 carries only the derivative. Per-evaluation aerodynamic applicability
 * metadata is intentionally discarded by the adapter without hidden mutable
 * accumulation.
 */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_provider_bind_float(
    const bbtc_eb_inertial_aerodynamic_provider_config_float_t* config,
    bbtc_eb_state_derivative_provider_float_t* out_provider
);


/** @brief Native-double B10 binding. */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_provider_bind_double(
    const bbtc_eb_inertial_aerodynamic_provider_config_double_t* config,
    bbtc_eb_state_derivative_provider_double_t* out_provider
);


/** @brief Native-long-double B10 binding. */
bbtc_status_e
bbtc_eb_inertial_aerodynamic_provider_bind_long_double(
    const bbtc_eb_inertial_aerodynamic_provider_config_long_double_t* config,
    bbtc_eb_state_derivative_provider_long_double_t* out_provider
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_INERTIAL_AERODYNAMIC_PROVIDER_H */

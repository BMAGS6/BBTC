/**
 * @file
 * @brief Inertial constant-drag composition for the generic derivative provider.
 *
 * EB2.3 binds immutable-during-use projectile/loading configuration, B7
 * reference-frame sampling, B5 environment sampling, and the accepted EB2.1
 * and EB2.2 aerodynamic primitives to the ordinary B10 rigid-body
 * state-derivative provider interface.
 */

#ifndef BBTC_EXTERNAL_BALLISTICS_INERTIAL_CONSTANT_DRAG_PROVIDER_H
#define BBTC_EXTERNAL_BALLISTICS_INERTIAL_CONSTANT_DRAG_PROVIDER_H

#include <bbtc/external_ballistics/constant_drag.h>
#include <bbtc/external_ballistics/environment_provider.h>
#include <bbtc/external_ballistics/force_moment.h>
#include <bbtc/external_ballistics/projectile.h>
#include <bbtc/external_ballistics/reference_frame_provider.h>
#include <bbtc/external_ballistics/state_derivative_provider.h>
#include <bbtc/status.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Native-float EB2.3 inertial constant-drag provider configuration. */
typedef struct bbtc_eb_inertial_constant_drag_provider_config_float_t
{
    /** Rigid-projectile physical properties stored by value. */
    bbtc_eb_projectile_properties_float_t projectile;

    /** Constant physical applied force/moment stored by value. */
    bbtc_eb_force_moment_float_t constant_force_moment;

    /** B7 descriptor stored by value; its context remains borrowed. */
    bbtc_eb_reference_frame_provider_float_t reference_frame_provider;

    /** B5 descriptor stored by value; its context remains borrowed. */
    bbtc_eb_environment_provider_float_t environment_provider;

    /** Constant-coefficient EB2.2 drag model stored by value. */
    bbtc_eb_constant_drag_model_float_t drag_model;
}
bbtc_eb_inertial_constant_drag_provider_config_float_t;

/** @brief Native-double EB2.3 inertial constant-drag provider configuration. */
typedef struct bbtc_eb_inertial_constant_drag_provider_config_double_t
{
    /** Rigid-projectile physical properties stored by value. */
    bbtc_eb_projectile_properties_double_t projectile;

    /** Constant physical applied force/moment stored by value. */
    bbtc_eb_force_moment_double_t constant_force_moment;

    /** B7 descriptor stored by value; its context remains borrowed. */
    bbtc_eb_reference_frame_provider_double_t reference_frame_provider;

    /** B5 descriptor stored by value; its context remains borrowed. */
    bbtc_eb_environment_provider_double_t environment_provider;

    /** Constant-coefficient EB2.2 drag model stored by value. */
    bbtc_eb_constant_drag_model_double_t drag_model;
}
bbtc_eb_inertial_constant_drag_provider_config_double_t;

/** @brief Native-long-double EB2.3 inertial constant-drag provider configuration. */
typedef struct bbtc_eb_inertial_constant_drag_provider_config_long_double_t
{
    /** Rigid-projectile physical properties stored by value. */
    bbtc_eb_projectile_properties_long_double_t projectile;

    /** Constant physical applied force/moment stored by value. */
    bbtc_eb_force_moment_long_double_t constant_force_moment;

    /** B7 descriptor stored by value; its context remains borrowed. */
    bbtc_eb_reference_frame_provider_long_double_t reference_frame_provider;

    /** B5 descriptor stored by value; its context remains borrowed. */
    bbtc_eb_environment_provider_long_double_t environment_provider;

    /** Constant-coefficient EB2.2 drag model stored by value. */
    bbtc_eb_constant_drag_model_long_double_t drag_model;
}
bbtc_eb_inertial_constant_drag_provider_config_long_double_t;

/**
 * @brief Validates one native-float EB2.3 provider configuration.
 *
 * Validation order is B3 projectile, B8 constant force/moment, EB2.2 drag
 * model, structural B7 callback validity, then structural B5 callback validity.
 * Provider callbacks are never invoked by validation. Null nested provider
 * context pointers are valid.
 */
bbtc_status_e
bbtc_eb_inertial_constant_drag_provider_config_validate_float(
    const bbtc_eb_inertial_constant_drag_provider_config_float_t* config
);

/** @brief Native-double validation with identical EB2.3 semantics. */
bbtc_status_e
bbtc_eb_inertial_constant_drag_provider_config_validate_double(
    const bbtc_eb_inertial_constant_drag_provider_config_double_t* config
);

/** @brief Native-long-double validation with identical EB2.3 semantics. */
bbtc_status_e
bbtc_eb_inertial_constant_drag_provider_config_validate_long_double(
    const bbtc_eb_inertial_constant_drag_provider_config_long_double_t* config
);

/**
 * @brief Binds one native-float EB2.3 configuration to an ordinary B10 provider.
 *
 * On success, `out_provider->context` borrows exactly `config`. The caller must
 * keep the configuration and all nested borrowed provider contexts alive and
 * semantically immutable during provider evaluation or B11 stepping. On any
 * failure with nonnull output, both descriptor fields compare equal to null.
 */
bbtc_status_e
bbtc_eb_inertial_constant_drag_provider_bind_float(
    const bbtc_eb_inertial_constant_drag_provider_config_float_t* config,
    bbtc_eb_state_derivative_provider_float_t* out_provider
);

/** @brief Native-double binding with identical EB2.3 semantics. */
bbtc_status_e
bbtc_eb_inertial_constant_drag_provider_bind_double(
    const bbtc_eb_inertial_constant_drag_provider_config_double_t* config,
    bbtc_eb_state_derivative_provider_double_t* out_provider
);

/** @brief Native-long-double binding with identical EB2.3 semantics. */
bbtc_status_e
bbtc_eb_inertial_constant_drag_provider_bind_long_double(
    const bbtc_eb_inertial_constant_drag_provider_config_long_double_t* config,
    bbtc_eb_state_derivative_provider_long_double_t* out_provider
);

#ifdef __cplusplus
}   /* extern "C" */
#endif

#endif /* BBTC_EXTERNAL_BALLISTICS_INERTIAL_CONSTANT_DRAG_PROVIDER_H */

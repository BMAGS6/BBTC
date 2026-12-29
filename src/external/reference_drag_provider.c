/**
 * @file reference_drag_provider.c
 * @brief Drag-1b4 reference-drag aerodynamic coefficient provider.
 *
 * This file is plumbing, not physics. Each callback:
 *
 *   1. checks its own arguments;
 *   2. delegates the Cd(Mach) lookup to the Drag-1b3c built-in evaluator
 *      for the configured model;
 *   3. multiplies by the caller's form factor;
 *   4. sets only the axial drag coefficient, negated for the body +X
 *      sign convention; and
 *   5. reports applicability honestly based on the aerodynamic angles.
 *
 * All domain checking of Mach, all invalid-model gating, all NaN/inf
 * handling for the Cd lookup are the built-in evaluator's
 * responsibility. This file adds the form-factor multiplication and the
 * coefficient-shape translation on top, no more.
 */

#include <bbtc/external_ballistics/reference_drag_provider.h>
#include <bbtc/external_ballistics/aerodynamic_angles.h>
#include <bbtc/external_ballistics/reference_drag_builtin.h>

#include <math.h>
#include <stddef.h>

/**
 * @brief Generate the config-validation, callback, and bind trio for one
 *        native precision family.
 *
 * CONFIG_VALIDATE, BUILTIN_EVALUATE, and the coefficient-result /
 * provider types are passed explicitly so each generated family is
 * visibly tied to its matching native entry points. Nothing is routed
 * through a cross-precision intermediate.
 */
#define BBTC_EB_DEFINE_REFERENCE_DRAG_PROVIDER(                              \
    SUFFIX, SCALAR, CONFIG_T, ANGLES_T, RESULT_T, PROVIDER_T               \
)                                                                          \
    bbtc_status_e                                                          \
    bbtc_eb_reference_drag_provider_config_validate_##SUFFIX(              \
        const CONFIG_T* const config                                       \
    )                                                                      \
    {                                                                      \
        if (config == NULL)                                                \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        /*                                                               \
         * Model identity is the primary semantic gate. An invalid        \
         * model identity outranks any form-factor problem: a GL or       \
         * unknown model is rejected before the form factor is examined,  \
         * mirroring the Drag-1b3b adapter's rule that unsupported tags   \
         * outrank NaN queries.                                           \
         */                                                               \
        bbtc_eb_reference_drag_catalog_entry_t entry = {0};                \
        const bbtc_status_e catalog_status =                              \
            bbtc_eb_reference_drag_catalog_get(config->model, &entry);     \
        if (catalog_status != BBTC_STATUS_SUCCESS)                         \
            return catalog_status;                                         \
                                                                           \
        if (!entry.built_in_available)                                     \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                \
                                                                           \
        if (entry.qualification != BBTC_EB_REFERENCE_DRAG_QUALIFIED)       \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                \
                                                                           \
        /*                                                               \
         * Form-factor validation follows the Drag-1a validator's         \
         * NaN-before-Inf-before-domain precedence.                       \
         */                                                               \
        if (isnan(config->form_factor))                                    \
            return BBTC_STATUS_NAN_INPUT;                                  \
                                                                           \
        if (isinf(config->form_factor))                                    \
            return BBTC_STATUS_NONFINITE_INPUT;                            \
                                                                           \
        if (config->form_factor <= (SCALAR)0)                              \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                             \
                                                                           \
        return BBTC_STATUS_SUCCESS;                                        \
    }                                                                      \
                                                                           \
                                                                           \
    static bbtc_status_e                                                   \
    bbtc_eb_reference_drag_provider_callback_##SUFFIX(                     \
        const void* const context,                                         \
        const SCALAR mach_number,                                          \
        const ANGLES_T* const aerodynamic_angles,                          \
        RESULT_T* const out_result                                         \
    )                                                                      \
    {                                                                      \
        if (out_result == NULL)                                            \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        /*                                                               \
         * Transactional initialization. Every later failure leaves the   \
         * complete result zeroed.                                        \
         */                                                               \
        *out_result = (RESULT_T){0};                                       \
                                                                           \
        if (context == NULL || aerodynamic_angles == NULL)                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        const CONFIG_T* const config = context;                            \
                                                                           \
        /*                                                               \
         * The built-in evaluator owns every domain/NaN/infinity check    \
         * on Mach and every model-availability gate. If it fails here,   \
         * the callback propagates its status unchanged.                  \
         */                                                               \
        SCALAR cd_ref = (SCALAR)0;                                         \
        const bbtc_status_e cd_status =                                    \
            bbtc_eb_reference_drag_builtin_evaluate_##SUFFIX(              \
                config->model, mach_number, &cd_ref);                      \
                                                                           \
        if (cd_status != BBTC_STATUS_SUCCESS)                              \
            return cd_status;                                              \
                                                                           \
        /*                                                               \
         * Apply the form factor. The config's form factor was already    \
         * validated at bind time, so multiplication is defined; we only  \
         * need to reject representational failure (underflow, overflow). \
         */                                                               \
        const SCALAR cd_actual = config->form_factor * cd_ref;             \
                                                                           \
        if (!isfinite(cd_actual) || cd_actual <= (SCALAR)0)                \
            return BBTC_STATUS_NUMERICAL_FAILURE;                          \
                                                                           \
        /*                                                               \
         * Applicability: binary check, no threshold. Zero angle means    \
         * the zero-yaw curve is being used exactly as defined. Nonzero   \
         * angle means transverse forces and moments are being reported   \
         * as zero when a real body would have nonzero values.            \
         */                                                               \
        bbtc_applicability_flags_t flags = BBTC_APPLICABILITY_NONE_REPORTED; \
        if (aerodynamic_angles->angle_of_attack_rad != (SCALAR)0           \
            || aerodynamic_angles->sideslip_angle_rad != (SCALAR)0)        \
        {                                                                  \
            flags = BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED;      \
        }                                                                  \
                                                                           \
        /*                                                               \
         * Coefficient shape. Body +X is forward; an axial drag force    \
         * that opposes forward motion therefore sets C_X to the         \
         * negative of the (positive) drag coefficient. All other         \
         * components are exact zero because the reference data carries   \
         * no transverse or moment information.                           \
         */                                                               \
        const RESULT_T result =                                            \
        {                                                                  \
            .coefficients =                                                \
            {                                                              \
                .force_x_coefficient     = -cd_actual,                     \
                .force_y_coefficient     = (SCALAR)0,                      \
                .force_z_coefficient     = (SCALAR)0,                      \
                .roll_moment_coefficient = (SCALAR)0,                      \
                .pitch_moment_coefficient = (SCALAR)0,                     \
                .yaw_moment_coefficient  = (SCALAR)0                       \
            },                                                             \
            .applicability_flags = flags                                   \
        };                                                                 \
                                                                           \
        *out_result = result;                                              \
        return BBTC_STATUS_SUCCESS;                                        \
    }                                                                      \
                                                                           \
                                                                           \
    bbtc_status_e                                                          \
    bbtc_eb_reference_drag_provider_bind_##SUFFIX(                         \
        const CONFIG_T* const config,                                      \
        PROVIDER_T* const out_provider                                     \
    )                                                                      \
    {                                                                      \
        if (out_provider == NULL)                                          \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        /*                                                               \
         * Fail-closed: no stale callback or context survives a failed    \
         * bind.                                                          \
         */                                                               \
        *out_provider = (PROVIDER_T){0};                                   \
                                                                           \
        if (config == NULL)                                                \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        const bbtc_status_e status =                                       \
            bbtc_eb_reference_drag_provider_config_validate_##SUFFIX(      \
                config);                                                   \
                                                                           \
        if (status != BBTC_STATUS_SUCCESS)                                 \
            return status;                                                 \
                                                                           \
        const PROVIDER_T provider =                                        \
        {                                                                  \
            .evaluate =                                                    \
                bbtc_eb_reference_drag_provider_callback_##SUFFIX,         \
            .context = config                                              \
        };                                                                 \
                                                                           \
        *out_provider = provider;                                          \
        return BBTC_STATUS_SUCCESS;                                        \
    }


BBTC_EB_DEFINE_REFERENCE_DRAG_PROVIDER(
    float,
    float,
    bbtc_eb_reference_drag_provider_config_float_t,
    bbtc_eb_aerodynamic_angles_float_t,
    bbtc_eb_aerodynamic_coefficient_result_float_t,
    bbtc_eb_aerodynamic_coefficient_provider_float_t
)

BBTC_EB_DEFINE_REFERENCE_DRAG_PROVIDER(
    double,
    double,
    bbtc_eb_reference_drag_provider_config_double_t,
    bbtc_eb_aerodynamic_angles_double_t,
    bbtc_eb_aerodynamic_coefficient_result_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_double_t
)

BBTC_EB_DEFINE_REFERENCE_DRAG_PROVIDER(
    long_double,
    long double,
    bbtc_eb_reference_drag_provider_config_long_double_t,
    bbtc_eb_aerodynamic_angles_long_double_t,
    bbtc_eb_aerodynamic_coefficient_result_long_double_t,
    bbtc_eb_aerodynamic_coefficient_provider_long_double_t
)

#undef BBTC_EB_DEFINE_REFERENCE_DRAG_PROVIDER


/**
 * @brief Generate the tri-precision form-factor helper.
 *
 * Uses the same NaN-before-Inf-before-domain precedence as the config
 * validator. The final finiteness check catches division that produces
 * a nonfinite or zero value even though both inputs were valid — for
 * example, underflow when SD is far smaller than BC.
 */
#define BBTC_EB_DEFINE_REFERENCE_DRAG_FORM_FACTOR(SUFFIX, SCALAR)          \
    bbtc_status_e                                                          \
    bbtc_eb_reference_drag_form_factor_##SUFFIX(                           \
        const SCALAR sectional_density_kg_per_m2,                          \
        const SCALAR ballistic_coefficient_kg_per_m2,                      \
        SCALAR* const out_form_factor                                      \
    )                                                                      \
    {                                                                      \
        if (out_form_factor == NULL)                                       \
            return BBTC_STATUS_INVALID_ARGUMENT;                           \
                                                                           \
        *out_form_factor = (SCALAR)0;                                      \
                                                                           \
        if (isnan(sectional_density_kg_per_m2)                             \
            || isnan(ballistic_coefficient_kg_per_m2))                     \
            return BBTC_STATUS_NAN_INPUT;                                  \
                                                                           \
        if (isinf(sectional_density_kg_per_m2)                             \
            || isinf(ballistic_coefficient_kg_per_m2))                     \
            return BBTC_STATUS_NONFINITE_INPUT;                            \
                                                                           \
        if (sectional_density_kg_per_m2 <= (SCALAR)0                       \
            || ballistic_coefficient_kg_per_m2 <= (SCALAR)0)               \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                             \
                                                                           \
        const SCALAR form_factor =                                         \
            sectional_density_kg_per_m2 / ballistic_coefficient_kg_per_m2; \
                                                                           \
        if (!isfinite(form_factor) || form_factor <= (SCALAR)0)            \
            return BBTC_STATUS_NUMERICAL_FAILURE;                          \
                                                                           \
        *out_form_factor = form_factor;                                    \
        return BBTC_STATUS_SUCCESS;                                        \
    }

BBTC_EB_DEFINE_REFERENCE_DRAG_FORM_FACTOR(float, float)
BBTC_EB_DEFINE_REFERENCE_DRAG_FORM_FACTOR(double, double)
BBTC_EB_DEFINE_REFERENCE_DRAG_FORM_FACTOR(long_double, long double)

#undef BBTC_EB_DEFINE_REFERENCE_DRAG_FORM_FACTOR

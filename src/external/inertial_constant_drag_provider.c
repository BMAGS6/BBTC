/**
 * @file
 * @brief EB2.3 inertial constant-drag B5/B7/B10 provider composition.
 */

#include <bbtc/external_ballistics/inertial_constant_drag_provider.h>

#include <bbtc/external_ballistics/inertial_vacuum.h>
#include <bbtc/external_ballistics/relative_air.h>

#include <math.h>
#include <stddef.h>

#define BBTC_EB_DEFINE_INERTIAL_CONSTANT_DRAG_PROVIDER(SUFFIX, SCALAR)       \
    bbtc_status_e                                                           \
    bbtc_eb_inertial_constant_drag_provider_config_validate_##SUFFIX(      \
        const bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t* \
            const config                                                    \
    )                                                                       \
    {                                                                       \
        if (config == NULL)                                                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                            \
                                                                            \
        bbtc_status_e status =                                              \
            bbtc_eb_projectile_properties_validate_##SUFFIX(                \
                &config->projectile                                         \
            );                                                              \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        status = bbtc_eb_force_moment_validate_##SUFFIX(                    \
            &config->constant_force_moment                                  \
        );                                                                  \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        status = bbtc_eb_constant_drag_model_validate_##SUFFIX(             \
            &config->drag_model                                             \
        );                                                                  \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        if (config->reference_frame_provider.sample == NULL)                \
            return BBTC_STATUS_INVALID_ARGUMENT;                            \
                                                                            \
        if (config->environment_provider.sample == NULL)                    \
            return BBTC_STATUS_INVALID_ARGUMENT;                            \
                                                                            \
        return BBTC_STATUS_SUCCESS;                                         \
    }                                                                       \
                                                                            \
    static int                                                              \
    bbtc_eb_inertial_constant_drag_frame_is_inertial_##SUFFIX(             \
        const bbtc_eb_reference_frame_sample_##SUFFIX##_t* const frame     \
    )                                                                       \
    {                                                                       \
        const SCALAR zero = (SCALAR)0;                                      \
                                                                            \
        return frame                                                        \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.x\
                    == zero                                                 \
            && frame                                                        \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.y\
                    == zero                                                 \
            && frame                                                        \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.z\
                    == zero                                                 \
            && frame                                                        \
                    ->reference_frame_angular_velocity_reference_rad_per_s.x\
                    == zero                                                 \
            && frame                                                        \
                    ->reference_frame_angular_velocity_reference_rad_per_s.y\
                    == zero                                                 \
            && frame                                                        \
                    ->reference_frame_angular_velocity_reference_rad_per_s.z\
                    == zero                                                 \
            && frame                                                        \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.x\
                    == zero                                                 \
            && frame                                                        \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.y\
                    == zero                                                 \
            && frame                                                        \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.z\
                    == zero;                                                \
    }                                                                       \
                                                                            \
    static bbtc_status_e                                                    \
    bbtc_eb_inertial_constant_drag_provider_evaluate_##SUFFIX(             \
        const void* const context,                                          \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const state,          \
        bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const            \
            out_derivative                                                  \
    )                                                                       \
    {                                                                       \
        const bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t* \
            const config = context;                                         \
                                                                            \
        bbtc_status_e status =                                              \
            bbtc_eb_inertial_constant_drag_provider_config_validate_##SUFFIX(\
                config                                                      \
            );                                                              \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t reference_frame = {0}; \
        status = bbtc_eb_reference_frame_provider_sample_##SUFFIX(          \
            &config->reference_frame_provider,                              \
            &state->position_m,                                             \
            state->time_s,                                                  \
            &reference_frame                                                \
        );                                                                  \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        if (!bbtc_eb_inertial_constant_drag_frame_is_inertial_##SUFFIX(    \
                &reference_frame                                            \
            ))                                                              \
        {                                                                   \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                 \
        }                                                                   \
                                                                            \
        if (config->drag_model.drag_coefficient == (SCALAR)0)              \
        {                                                                   \
            return bbtc_eb_inertial_vacuum_derivative_evaluate_##SUFFIX(   \
                state,                                                      \
                &config->projectile,                                        \
                &reference_frame,                                           \
                &config->constant_force_moment,                             \
                out_derivative                                              \
            );                                                              \
        }                                                                   \
                                                                            \
        bbtc_eb_environment_sample_##SUFFIX##_t environment = {0};          \
        status = bbtc_eb_environment_provider_sample_##SUFFIX(              \
            &config->environment_provider,                                  \
            &state->position_m,                                             \
            state->time_s,                                                  \
            &environment                                                    \
        );                                                                  \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        bbtc_eb_relative_air_##SUFFIX##_t relative_air = {0};              \
        status = bbtc_eb_relative_air_evaluate_##SUFFIX(                    \
            &state->velocity_m_per_s,                                       \
            &environment,                                                   \
            &relative_air                                                   \
        );                                                                  \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        bbtc_eb_force_moment_##SUFFIX##_t drag_force_moment = {0};         \
        status = bbtc_eb_constant_drag_evaluate_##SUFFIX(                   \
            config->projectile.reference_area_m2,                           \
            &config->drag_model,                                            \
            &relative_air,                                                  \
            &drag_force_moment                                              \
        );                                                                  \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        bbtc_eb_force_moment_##SUFFIX##_t composed_force_moment =          \
            config->constant_force_moment;                                  \
                                                                            \
        composed_force_moment.applied_force_reference_n.x +=                \
            drag_force_moment.applied_force_reference_n.x;                  \
        composed_force_moment.applied_force_reference_n.y +=                \
            drag_force_moment.applied_force_reference_n.y;                  \
        composed_force_moment.applied_force_reference_n.z +=                \
            drag_force_moment.applied_force_reference_n.z;                  \
                                                                            \
        if (!isfinite(composed_force_moment.applied_force_reference_n.x)   \
            || !isfinite(                                                   \
                composed_force_moment.applied_force_reference_n.y          \
            )                                                               \
            || !isfinite(                                                   \
                composed_force_moment.applied_force_reference_n.z          \
            ))                                                              \
        {                                                                   \
            return BBTC_STATUS_NUMERICAL_FAILURE;                           \
        }                                                                   \
                                                                            \
        status = bbtc_eb_force_moment_validate_##SUFFIX(                    \
            &composed_force_moment                                          \
        );                                                                  \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return BBTC_STATUS_NUMERICAL_FAILURE;                           \
                                                                            \
        return bbtc_eb_inertial_vacuum_derivative_evaluate_##SUFFIX(       \
            state,                                                          \
            &config->projectile,                                            \
            &reference_frame,                                               \
            &composed_force_moment,                                         \
            out_derivative                                                  \
        );                                                                  \
    }                                                                       \
                                                                            \
    bbtc_status_e                                                           \
    bbtc_eb_inertial_constant_drag_provider_bind_##SUFFIX(                 \
        const bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t* \
            const config,                                                   \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t* const out_provider \
    )                                                                       \
    {                                                                       \
        if (out_provider == NULL)                                           \
            return BBTC_STATUS_INVALID_ARGUMENT;                            \
                                                                            \
        *out_provider =                                                     \
            (bbtc_eb_state_derivative_provider_##SUFFIX##_t){0};           \
                                                                            \
        if (config == NULL)                                                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                            \
                                                                            \
        const bbtc_status_e status =                                        \
            bbtc_eb_inertial_constant_drag_provider_config_validate_##SUFFIX(\
                config                                                      \
            );                                                              \
        if (status != BBTC_STATUS_SUCCESS)                                  \
            return status;                                                  \
                                                                            \
        out_provider->evaluate =                                            \
            bbtc_eb_inertial_constant_drag_provider_evaluate_##SUFFIX;     \
        out_provider->context = config;                                     \
        return BBTC_STATUS_SUCCESS;                                         \
    }

BBTC_EB_DEFINE_INERTIAL_CONSTANT_DRAG_PROVIDER(float, float)
BBTC_EB_DEFINE_INERTIAL_CONSTANT_DRAG_PROVIDER(double, double)
BBTC_EB_DEFINE_INERTIAL_CONSTANT_DRAG_PROVIDER(long_double, long double)

#undef BBTC_EB_DEFINE_INERTIAL_CONSTANT_DRAG_PROVIDER

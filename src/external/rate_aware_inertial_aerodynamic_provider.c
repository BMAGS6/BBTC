/**
 * @file rate_aware_inertial_aerodynamic_provider.c
 * @brief EB4.5 complete rate-aware inertial aerodynamic composition.
 *
 * This is an orchestration layer, not a new physics model. EB2.1 owns relative
 * air, EB3.1 owns body-relative air, EB3.2 owns aerodynamic angles, EB4.1 owns
 * dimensionless body-rate coordinates, EB4.2 owns rate-aware coefficient
 * dispatch, EB3.4 owns aerodynamic dimensionalization, and EB1.1 owns rigid-body
 * equations plus gravity.
 *
 * EB4.5 owns sequencing, structural-zero selection, the unsupported
 * pure-rotation-at-zero-speed boundary, B8 load addition, applicability
 * propagation, and B10 binding.
 */

#include <bbtc/external_ballistics/rate_aware_inertial_aerodynamic_provider.h>

#include <bbtc/external_ballistics/aerodynamic_angles.h>
#include <bbtc/external_ballistics/aerodynamic_force_moment.h>
#include <bbtc/external_ballistics/body_relative_air.h>
#include <bbtc/external_ballistics/dimensionless_body_rates.h>
#include <bbtc/external_ballistics/inertial_vacuum.h>
#include <bbtc/external_ballistics/relative_air.h>

#include <math.h>
#include <stddef.h>


/**
 * @brief Define one native EB4.5 scalar family.
 *
 * Every expansion calls only matching native-family APIs. No float family is
 * routed through another family and no second physical law is introduced.
 */
#define BBTC_EB_DEFINE_RATE_AWARE_INERTIAL_AERODYNAMIC_PROVIDER(SUFFIX, SCALAR)                              \
    bbtc_status_e                                                                                            \
    bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                               \
        const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t*                          \
            const config                                                                                     \
    )                                                                                                        \
    {                                                                                                        \
        if (config == NULL)                                                                                  \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        bbtc_status_e status =                                                                               \
            bbtc_eb_projectile_properties_validate_##SUFFIX(                                                 \
                &config->projectile                                                                          \
            );                                                                                               \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        status = bbtc_eb_force_moment_validate_##SUFFIX(                                                     \
            &config->constant_force_moment                                                                   \
        );                                                                                                   \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        /* Structural validation never invokes a caller provider. */                                         \
        if (config->reference_frame_provider.sample == NULL)                                                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        if (config->environment_provider.sample == NULL)                                                     \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        if (config->body_rate_aerodynamic_coefficient_provider.evaluate == NULL)                             \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int                                                                                               \
    bbtc_eb_rate_aware_inertial_aerodynamic_frame_is_inertial_##SUFFIX(                                      \
        const bbtc_eb_reference_frame_sample_##SUFFIX##_t* const frame                                       \
    )                                                                                                        \
    {                                                                                                        \
        const SCALAR zero = (SCALAR)0;                                                                       \
                                                                                                             \
        /* Gravity is physical acceleration, not unsupported frame motion. */                                \
        return frame                                                                                         \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.x                               \
                    == zero                                                                                  \
            && frame                                                                                         \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.y                               \
                    == zero                                                                                  \
            && frame                                                                                         \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.z                               \
                    == zero                                                                                  \
            && frame                                                                                         \
                    ->reference_frame_angular_velocity_reference_rad_per_s.x                                 \
                    == zero                                                                                  \
            && frame                                                                                         \
                    ->reference_frame_angular_velocity_reference_rad_per_s.y                                 \
                    == zero                                                                                  \
            && frame                                                                                         \
                    ->reference_frame_angular_velocity_reference_rad_per_s.z                                 \
                    == zero                                                                                  \
            && frame                                                                                         \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.x                            \
                    == zero                                                                                  \
            && frame                                                                                         \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.y                            \
                    == zero                                                                                  \
            && frame                                                                                         \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.z                            \
                    == zero;                                                                                 \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static int                                                                                               \
    bbtc_eb_rate_aware_inertial_aerodynamic_body_rotation_is_zero_##SUFFIX(                                  \
        const bbtc_eb_vec3_##SUFFIX##_t* const angular_velocity                                              \
    )                                                                                                        \
    {                                                                                                        \
        const SCALAR zero = (SCALAR)0;                                                                       \
        return angular_velocity->x == zero                                                                   \
            && angular_velocity->y == zero                                                                   \
            && angular_velocity->z == zero;                                                                  \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static bbtc_status_e                                                                                     \
    bbtc_eb_rate_aware_inertial_aerodynamic_compose_force_moment_##SUFFIX(                                   \
        const bbtc_eb_force_moment_##SUFFIX##_t* const constant_load,                                        \
        const bbtc_eb_force_moment_##SUFFIX##_t* const aerodynamic_load,                                     \
        bbtc_eb_force_moment_##SUFFIX##_t* const out_load                                                    \
    )                                                                                                        \
    {                                                                                                        \
        bbtc_eb_force_moment_##SUFFIX##_t composed = *constant_load;                                         \
                                                                                                             \
        composed.applied_force_reference_n.x +=                                                              \
            aerodynamic_load->applied_force_reference_n.x;                                                   \
        composed.applied_force_reference_n.y +=                                                              \
            aerodynamic_load->applied_force_reference_n.y;                                                   \
        composed.applied_force_reference_n.z +=                                                              \
            aerodynamic_load->applied_force_reference_n.z;                                                   \
                                                                                                             \
        composed.applied_moment_body_n_m.x +=                                                                \
            aerodynamic_load->applied_moment_body_n_m.x;                                                     \
        composed.applied_moment_body_n_m.y +=                                                                \
            aerodynamic_load->applied_moment_body_n_m.y;                                                     \
        composed.applied_moment_body_n_m.z +=                                                                \
            aerodynamic_load->applied_moment_body_n_m.z;                                                     \
                                                                                                             \
        /* Both inputs are finite; nonfinite addition is generated failure. */                               \
        if (!isfinite(composed.applied_force_reference_n.x)                                                  \
            || !isfinite(composed.applied_force_reference_n.y)                                               \
            || !isfinite(composed.applied_force_reference_n.z)                                               \
            || !isfinite(composed.applied_moment_body_n_m.x)                                                 \
            || !isfinite(composed.applied_moment_body_n_m.y)                                                 \
            || !isfinite(composed.applied_moment_body_n_m.z))                                                \
        {                                                                                                    \
            return BBTC_STATUS_NUMERICAL_FAILURE;                                                            \
        }                                                                                                    \
                                                                                                             \
        *out_load = composed;                                                                                \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    bbtc_status_e                                                                                            \
    bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                               \
        const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t*                          \
            const config,                                                                                    \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const state,                                            \
        bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t* const out_result                        \
    )                                                                                                        \
    {                                                                                                        \
        if (out_result == NULL)                                                                              \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        *out_result =                                                                                        \
            (bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t){0};                                \
                                                                                                             \
        if (config == NULL || state == NULL)                                                                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        /* B2 state validation intentionally precedes configuration validation. */                           \
        bbtc_status_e status =                                                                               \
            bbtc_eb_rigid_body_state_validate_##SUFFIX(state);                                               \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        status =                                                                                             \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                       \
                config                                                                                       \
            );                                                                                               \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        /* B7-before-B5 ordering is externally observable and frozen. */                                     \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t reference_frame = {0};                                   \
        status = bbtc_eb_reference_frame_provider_sample_##SUFFIX(                                           \
            &config->reference_frame_provider,                                                               \
            &state->position_m,                                                                              \
            state->time_s,                                                                                   \
            &reference_frame                                                                                 \
        );                                                                                                   \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        if (!bbtc_eb_rate_aware_inertial_aerodynamic_frame_is_inertial_##SUFFIX(                             \
                &reference_frame                                                                             \
            ))                                                                                               \
        {                                                                                                    \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                                                  \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_environment_sample_##SUFFIX##_t environment = {0};                                           \
        status = bbtc_eb_environment_provider_sample_##SUFFIX(                                               \
            &config->environment_provider,                                                                   \
            &state->position_m,                                                                              \
            state->time_s,                                                                                   \
            &environment                                                                                     \
        );                                                                                                   \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        bbtc_eb_relative_air_##SUFFIX##_t relative_air = {0};                                                \
        status = bbtc_eb_relative_air_evaluate_##SUFFIX(                                                     \
            &state->velocity_m_per_s,                                                                        \
            &environment,                                                                                    \
            &relative_air                                                                                    \
        );                                                                                                   \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        bbtc_eb_force_moment_##SUFFIX##_t aerodynamic_force_moment = {0};                                    \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t coefficient_result = {0};                        \
        int structural_zero_load = 0;                                                                        \
                                                                                                             \
        /* Vacuum takes precedence over the zero-speed rotational restriction. */                            \
        if (environment.air_density_kg_per_m3 == (SCALAR)0)                                                  \
        {                                                                                                    \
            structural_zero_load = 1;                                                                        \
        }                                                                                                    \
        else if (relative_air.projectile_relative_to_air_speed_m_per_s                                       \
                 == (SCALAR)0)                                                                               \
        {                                                                                                    \
            /*                                                                                               \
             * EB4.1 divides by V and is never called at exact zero speed.                                   \
             * A rotating body in positive-density still air needs a                                         \
             * pure-rotation aerodynamic model that EB4.5 does not implement.                                \
             */                                                                                              \
            if (!bbtc_eb_rate_aware_inertial_aerodynamic_body_rotation_is_zero_##SUFFIX(                     \
                    &state->angular_velocity_body_rad_per_s                                                  \
                ))                                                                                           \
            {                                                                                                \
                return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                                              \
            }                                                                                                \
                                                                                                             \
            structural_zero_load = 1;                                                                        \
        }                                                                                                    \
        else                                                                                                 \
        {                                                                                                    \
            bbtc_eb_vec3_##SUFFIX##_t body_relative_air = {0};                                               \
            status = bbtc_eb_body_relative_air_evaluate_##SUFFIX(                                            \
                &state->orientation_world_from_body,                                                         \
                &relative_air                                                                                \
                    .projectile_relative_to_air_velocity_world_m_per_s,                                      \
                &body_relative_air                                                                           \
            );                                                                                               \
                                                                                                             \
            if (status != BBTC_STATUS_SUCCESS)                                                               \
                return status;                                                                               \
                                                                                                             \
            bbtc_eb_aerodynamic_angles_##SUFFIX##_t aerodynamic_angles = {0};                                \
            status = bbtc_eb_aerodynamic_angles_evaluate_##SUFFIX(                                           \
                &body_relative_air,                                                                          \
                &aerodynamic_angles                                                                          \
            );                                                                                               \
                                                                                                             \
            if (status != BBTC_STATUS_SUCCESS)                                                               \
                return status;                                                                               \
                                                                                                             \
            bbtc_eb_dimensionless_body_rates_##SUFFIX##_t body_rates = {0};                                  \
            status = bbtc_eb_dimensionless_body_rates_evaluate_##SUFFIX(                                     \
                &state->angular_velocity_body_rad_per_s,                                                     \
                config->projectile.reference_diameter_m,                                                     \
                relative_air.projectile_relative_to_air_speed_m_per_s,                                       \
                &body_rates                                                                                  \
            );                                                                                               \
                                                                                                             \
            if (status != BBTC_STATUS_SUCCESS)                                                               \
                return status;                                                                               \
                                                                                                             \
            status = bbtc_eb_body_rate_aerodynamic_coefficient_provider_evaluate_##SUFFIX(                   \
                &config->body_rate_aerodynamic_coefficient_provider,                                         \
                relative_air.mach_number,                                                                    \
                &aerodynamic_angles,                                                                         \
                &body_rates,                                                                                 \
                &coefficient_result                                                                          \
            );                                                                                               \
                                                                                                             \
            if (status != BBTC_STATUS_SUCCESS)                                                               \
                return status;                                                                               \
                                                                                                             \
            status = bbtc_eb_aerodynamic_force_moment_evaluate_##SUFFIX(                                     \
                relative_air.dynamic_pressure_pa,                                                            \
                config->projectile.reference_area_m2,                                                        \
                config->projectile.reference_diameter_m,                                                     \
                &state->orientation_world_from_body,                                                         \
                &coefficient_result.coefficients,                                                            \
                &aerodynamic_force_moment                                                                    \
            );                                                                                               \
                                                                                                             \
            if (status != BBTC_STATUS_SUCCESS)                                                               \
                return status;                                                                               \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_force_moment_##SUFFIX##_t composed_force_moment = {0};                                       \
        status =                                                                                             \
            bbtc_eb_rate_aware_inertial_aerodynamic_compose_force_moment_##SUFFIX(                           \
                &config->constant_force_moment,                                                              \
                &aerodynamic_force_moment,                                                                   \
                &composed_force_moment                                                                       \
            );                                                                                               \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t derivative = {0};                                   \
        status = bbtc_eb_inertial_vacuum_derivative_evaluate_##SUFFIX(                                       \
            state,                                                                                           \
            &config->projectile,                                                                             \
            &reference_frame,                                                                                \
            &composed_force_moment,                                                                          \
            &derivative                                                                                      \
        );                                                                                                   \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        const bbtc_applicability_flags_t applicability_flags =                                               \
            structural_zero_load                                                                             \
                ? BBTC_APPLICABILITY_NONE_REPORTED                                                           \
                : coefficient_result.applicability_flags;                                                    \
                                                                                                             \
        const bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t result =                           \
        {                                                                                                    \
            .derivative = derivative,                                                                        \
            .applicability_flags = applicability_flags                                                       \
        };                                                                                                   \
                                                                                                             \
        *out_result = result;                                                                                \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    static bbtc_status_e                                                                                     \
    bbtc_eb_rate_aware_inertial_aerodynamic_provider_callback_##SUFFIX(                                      \
        const void* const context,                                                                           \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const state,                                            \
        bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const out_derivative                               \
    )                                                                                                        \
    {                                                                                                        \
        if (out_derivative == NULL)                                                                          \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        *out_derivative =                                                                                    \
            (bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t){0};                                           \
                                                                                                             \
        if (context == NULL || state == NULL)                                                                \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t result = {0};                            \
        const bbtc_status_e status =                                                                         \
            bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                context,                                                                                     \
                state,                                                                                       \
                &result                                                                                      \
            );                                                                                               \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        /* B10 intentionally has no applicability output channel. */                                         \
        *out_derivative = result.derivative;                                                                 \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    bbtc_status_e                                                                                            \
    bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                                          \
        const bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t*                          \
            const config,                                                                                    \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t* const out_provider                                   \
    )                                                                                                        \
    {                                                                                                        \
        if (out_provider == NULL)                                                                            \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        *out_provider =                                                                                      \
            (bbtc_eb_state_derivative_provider_##SUFFIX##_t){0};                                             \
                                                                                                             \
        if (config == NULL)                                                                                  \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        const bbtc_status_e status =                                                                         \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_validate_##SUFFIX(                       \
                config                                                                                       \
            );                                                                                               \
                                                                                                             \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        out_provider->evaluate =                                                                             \
            bbtc_eb_rate_aware_inertial_aerodynamic_provider_callback_##SUFFIX;                              \
        out_provider->context = config;                                                                      \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }


BBTC_EB_DEFINE_RATE_AWARE_INERTIAL_AERODYNAMIC_PROVIDER(float, float)
BBTC_EB_DEFINE_RATE_AWARE_INERTIAL_AERODYNAMIC_PROVIDER(double, double)
BBTC_EB_DEFINE_RATE_AWARE_INERTIAL_AERODYNAMIC_PROVIDER(
    long_double,
    long double
)

#undef BBTC_EB_DEFINE_RATE_AWARE_INERTIAL_AERODYNAMIC_PROVIDER

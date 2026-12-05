/**
 * @file
 * @brief EB3.5 complete inertial aerodynamic derivative composition.
 *
 * This implementation is deliberately orchestration-heavy and physics-light.
 * Every physical primitive was already sealed by an earlier milestone. EB3.5
 * is responsible for calling those primitives in the accepted order, enforcing
 * the inertial-frame restriction, recognizing structural zero aerodynamic load,
 * composing physical B8 loads, preserving applicability metadata, and exposing
 * the result through both a direct API and the generic B10 provider boundary.
 *
 * No aerodynamic law is duplicated here. In particular:
 *
 * - EB2.1 owns relative-air speed, Mach, and dynamic pressure;
 * - EB3.1 owns reference-to-body relative-air transformation;
 * - EB3.2 owns aerodynamic-angle kinematics and degeneracy handling;
 * - the configured coefficient provider owns dimensionless coefficients;
 * - EB3.4 owns aerodynamic dimensionalization and force rotation; and
 * - EB1.1 owns rigid-body equations of motion and gravity application.
 *
 * Keeping those responsibilities separated prevents this composition layer
 * from silently developing its own sign conventions, coordinate transforms, or
 * numerical approximations.
 */

#include <bbtc/external_ballistics/inertial_aerodynamic_provider.h>

#include <bbtc/external_ballistics/aerodynamic_angles.h>
#include <bbtc/external_ballistics/aerodynamic_force_moment.h>
#include <bbtc/external_ballistics/body_relative_air.h>
#include <bbtc/external_ballistics/inertial_vacuum.h>
#include <bbtc/external_ballistics/relative_air.h>

#include <math.h>
#include <stddef.h>


/**
 * @brief Define one native EB3.5 inertial-aerodynamic composition family.
 *
 * The generated float, double, and long-double paths invoke only matching
 * native-family APIs. There is no cross-family conversion or shared
 * double-precision implementation.
 */
#define BBTC_EB_DEFINE_INERTIAL_AERODYNAMIC_PROVIDER(SUFFIX, SCALAR)           \
    bbtc_status_e                                                              \
    bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(           \
        const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t*      \
            const config                                                       \
    )                                                                          \
    {                                                                          \
        if (config == NULL)                                                    \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        bbtc_status_e status =                                                 \
            bbtc_eb_projectile_properties_validate_##SUFFIX(                   \
                &config->projectile                                            \
            );                                                                 \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        status = bbtc_eb_force_moment_validate_##SUFFIX(                       \
            &config->constant_force_moment                                     \
        );                                                                     \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        /*                                                                     \
         * Provider validation is structural only. Calling providers here     \
         * would turn configuration validation into stateful physics work and \
         * violate the accepted EB3.5 boundary.                                \
         */                                                                    \
        if (config->reference_frame_provider.sample == NULL)                   \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        if (config->environment_provider.sample == NULL)                       \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        if (config->aerodynamic_coefficient_provider.evaluate == NULL)         \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    static int                                                                 \
    bbtc_eb_inertial_aerodynamic_frame_is_inertial_##SUFFIX(                  \
        const bbtc_eb_reference_frame_sample_##SUFFIX##_t* const frame        \
    )                                                                          \
    {                                                                          \
        const SCALAR zero = (SCALAR)0;                                         \
                                                                               \
        /*                                                                     \
         * Positive and negative zero compare equal, exactly matching the      \
         * accepted inertial restriction. Gravity is intentionally absent     \
         * from this predicate because physical gravitational acceleration is  \
         * permitted and is consumed later by EB1.1.                           \
         */                                                                    \
        return frame                                                           \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.x \
                    == zero                                                    \
            && frame                                                           \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.y \
                    == zero                                                    \
            && frame                                                           \
                    ->reference_frame_origin_acceleration_reference_m_per_s2.z \
                    == zero                                                    \
            && frame                                                           \
                    ->reference_frame_angular_velocity_reference_rad_per_s.x   \
                    == zero                                                    \
            && frame                                                           \
                    ->reference_frame_angular_velocity_reference_rad_per_s.y   \
                    == zero                                                    \
            && frame                                                           \
                    ->reference_frame_angular_velocity_reference_rad_per_s.z   \
                    == zero                                                    \
            && frame                                                           \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.x \
                    == zero                                                    \
            && frame                                                           \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.y \
                    == zero                                                    \
            && frame                                                           \
                    ->reference_frame_angular_acceleration_reference_rad_per_s2.z \
                    == zero;                                                   \
    }                                                                          \
                                                                               \
                                                                               \
    static bbtc_status_e                                                       \
    bbtc_eb_inertial_aerodynamic_compose_force_moment_##SUFFIX(               \
        const bbtc_eb_force_moment_##SUFFIX##_t* const constant_load,         \
        const bbtc_eb_force_moment_##SUFFIX##_t* const aerodynamic_load,      \
        bbtc_eb_force_moment_##SUFFIX##_t* const out_load                     \
    )                                                                          \
    {                                                                          \
        /*                                                                     \
         * B8 already fixes both coordinate conventions: force is in active   \
         * reference axes and moment is in body axes about the center of mass.\
         * Composition is therefore componentwise addition with no transform. \
         */                                                                    \
        bbtc_eb_force_moment_##SUFFIX##_t composed = *constant_load;          \
                                                                               \
        composed.applied_force_reference_n.x +=                               \
            aerodynamic_load->applied_force_reference_n.x;                    \
        composed.applied_force_reference_n.y +=                               \
            aerodynamic_load->applied_force_reference_n.y;                    \
        composed.applied_force_reference_n.z +=                               \
            aerodynamic_load->applied_force_reference_n.z;                    \
                                                                               \
        composed.applied_moment_body_n_m.x +=                                 \
            aerodynamic_load->applied_moment_body_n_m.x;                      \
        composed.applied_moment_body_n_m.y +=                                 \
            aerodynamic_load->applied_moment_body_n_m.y;                      \
        composed.applied_moment_body_n_m.z +=                                 \
            aerodynamic_load->applied_moment_body_n_m.z;                      \
                                                                               \
        /*                                                                     \
         * Both operands were already finite. Any nonfinite component here    \
         * was therefore generated by otherwise valid finite addition and is  \
         * classified as numerical failure rather than input failure.          \
         */                                                                    \
        if (!isfinite(composed.applied_force_reference_n.x)                   \
            || !isfinite(composed.applied_force_reference_n.y)                \
            || !isfinite(composed.applied_force_reference_n.z)                \
            || !isfinite(composed.applied_moment_body_n_m.x)                  \
            || !isfinite(composed.applied_moment_body_n_m.y)                  \
            || !isfinite(composed.applied_moment_body_n_m.z))                 \
        {                                                                      \
            return BBTC_STATUS_NUMERICAL_FAILURE;                              \
        }                                                                      \
                                                                               \
        *out_load = composed;                                                  \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    bbtc_status_e                                                              \
    bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(                           \
        const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t*      \
            const config,                                                      \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const state,             \
        bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t* const out_result    \
    )                                                                          \
    {                                                                          \
        if (out_result == NULL)                                                \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        /*                                                                     \
         * Public output is established before every later validation. No     \
         * partial derivative or applicability metadata survives failure.      \
         */                                                                    \
        *out_result =                                                          \
            (bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t){0};            \
                                                                               \
        if (config == NULL || state == NULL)                                  \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        /* B2 state validation precedes EB3.5 configuration validation. */     \
        bbtc_status_e status =                                                 \
            bbtc_eb_rigid_body_state_validate_##SUFFIX(state);                \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        status =                                                               \
            bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                config                                                         \
            );                                                                 \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        /*                                                                     \
         * B7 must be sampled before B5. This ordering is externally visible  \
         * through provider side effects and is therefore part of the contract.\
         */                                                                    \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t reference_frame = {0};    \
                                                                               \
        status = bbtc_eb_reference_frame_provider_sample_##SUFFIX(             \
            &config->reference_frame_provider,                                 \
            &state->position_m,                                                \
            state->time_s,                                                     \
            &reference_frame                                                   \
        );                                                                     \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        /*                                                                     \
         * EB3.5 contains no Coriolis, centrifugal, Euler, or translating-    \
         * frame corrections. Reject unsupported frame motion before B5 is    \
         * touched so later callbacks cannot observe an invalid composition.  \
         */                                                                    \
        if (!bbtc_eb_inertial_aerodynamic_frame_is_inertial_##SUFFIX(         \
                &reference_frame                                               \
            ))                                                                 \
        {                                                                      \
            return BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;                    \
        }                                                                      \
                                                                               \
        bbtc_eb_environment_sample_##SUFFIX##_t environment = {0};            \
                                                                               \
        status = bbtc_eb_environment_provider_sample_##SUFFIX(                 \
            &config->environment_provider,                                     \
            &state->position_m,                                                \
            state->time_s,                                                     \
            &environment                                                       \
        );                                                                     \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        bbtc_eb_relative_air_##SUFFIX##_t relative_air = {0};                 \
                                                                               \
        status = bbtc_eb_relative_air_evaluate_##SUFFIX(                       \
            &state->velocity_m_per_s,                                          \
            &environment,                                                      \
            &relative_air                                                      \
        );                                                                     \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        bbtc_eb_force_moment_##SUFFIX##_t aerodynamic_force_moment = {0};     \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t                   \
            coefficient_result = {0};                                          \
                                                                               \
        /*                                                                     \
         * The fast path is structural, not merely representational. Exact    \
         * zero density means no aerodynamic medium. Exact zero relative-air  \
         * speed means no aerodynamic flow direction. Both make the load zero \
         * without requiring undefined angles or an irrelevant model call.    \
         *                                                                     \
         * Critically, dynamic_pressure_pa == 0 is NOT sufficient. q may      \
         * underflow to zero while density and speed remain positive. Such a  \
         * flow continues through coefficient evaluation so applicability     \
         * metadata remains observable.                                       \
         */                                                                    \
        const int structural_zero_load =                                      \
            environment.air_density_kg_per_m3 == (SCALAR)0                    \
            || relative_air.projectile_relative_to_air_speed_m_per_s          \
                == (SCALAR)0;                                                  \
                                                                               \
        if (!structural_zero_load)                                             \
        {                                                                      \
            bbtc_eb_vec3_##SUFFIX##_t body_relative_air = {0};                \
                                                                               \
            status = bbtc_eb_body_relative_air_evaluate_##SUFFIX(              \
                &state->orientation_world_from_body,                           \
                &relative_air                                                  \
                    .projectile_relative_to_air_velocity_world_m_per_s,         \
                &body_relative_air                                             \
            );                                                                 \
                                                                               \
            if (status != BBTC_STATUS_SUCCESS)                                 \
                return status;                                                 \
                                                                               \
            bbtc_eb_aerodynamic_angles_##SUFFIX##_t aerodynamic_angles = {0}; \
                                                                               \
            status = bbtc_eb_aerodynamic_angles_evaluate_##SUFFIX(             \
                &body_relative_air,                                            \
                &aerodynamic_angles                                            \
            );                                                                 \
                                                                               \
            if (status != BBTC_STATUS_SUCCESS)                                 \
                return status;                                                 \
                                                                               \
            status =                                                          \
                bbtc_eb_aerodynamic_coefficient_provider_evaluate_##SUFFIX(   \
                    &config->aerodynamic_coefficient_provider,                 \
                    relative_air.mach_number,                                  \
                    &aerodynamic_angles,                                       \
                    &coefficient_result                                        \
                );                                                             \
                                                                               \
            if (status != BBTC_STATUS_SUCCESS)                                 \
                return status;                                                 \
                                                                               \
            status = bbtc_eb_aerodynamic_force_moment_evaluate_##SUFFIX(      \
                relative_air.dynamic_pressure_pa,                              \
                config->projectile.reference_area_m2,                         \
                config->projectile.reference_diameter_m,                      \
                &state->orientation_world_from_body,                           \
                &coefficient_result.coefficients,                              \
                &aerodynamic_force_moment                                      \
            );                                                                 \
                                                                               \
            if (status != BBTC_STATUS_SUCCESS)                                 \
                return status;                                                 \
                                                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_force_moment_##SUFFIX##_t composed_force_moment = {0};        \
                                                                               \
        status =                                                               \
            bbtc_eb_inertial_aerodynamic_compose_force_moment_##SUFFIX(       \
                &config->constant_force_moment,                                \
                &aerodynamic_force_moment,                                     \
                &composed_force_moment                                         \
            );                                                                 \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t derivative = {0};    \
                                                                               \
        status = bbtc_eb_inertial_vacuum_derivative_evaluate_##SUFFIX(        \
            state,                                                             \
            &config->projectile,                                               \
            &reference_frame,                                                  \
            &composed_force_moment,                                            \
            &derivative                                                        \
        );                                                                     \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        /*                                                                     \
         * Applicability is copied only after the complete physical path,      \
         * including B8 composition and EB1.1, has succeeded. This follows    \
         * the accepted direct-evaluator sequence literally and keeps model    \
         * metadata coupled to a successfully committed derivative.            \
         */                                                                    \
        const bbtc_applicability_flags_t applicability_flags =                 \
            structural_zero_load                                               \
                ? BBTC_APPLICABILITY_NONE_REPORTED                             \
                : coefficient_result.applicability_flags;                      \
                                                                               \
        const bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result =       \
        {                                                                      \
            .derivative = derivative,                                          \
            .applicability_flags = applicability_flags                         \
        };                                                                     \
                                                                               \
        *out_result = result;                                                  \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    static bbtc_status_e                                                       \
    bbtc_eb_inertial_aerodynamic_provider_callback_##SUFFIX(                  \
        const void* const context,                                             \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const state,             \
        bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const               \
            out_derivative                                                     \
    )                                                                          \
    {                                                                          \
        if (out_derivative == NULL)                                            \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        *out_derivative =                                                      \
            (bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t){0};            \
                                                                               \
        if (context == NULL || state == NULL)                                 \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t result = {0};       \
                                                                               \
        const bbtc_status_e status =                                           \
            bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(                   \
                context,                                                       \
                state,                                                         \
                &result                                                        \
            );                                                                 \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        /*                                                                     \
         * B10 has no applicability channel. Discard metadata explicitly and  \
         * expose only the derivative. No hidden "last result" state exists.  \
         */                                                                    \
        *out_derivative = result.derivative;                                   \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    bbtc_status_e                                                              \
    bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(                      \
        const bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t*      \
            const config,                                                      \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t* const out_provider    \
    )                                                                          \
    {                                                                          \
        if (out_provider == NULL)                                              \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        *out_provider =                                                        \
            (bbtc_eb_state_derivative_provider_##SUFFIX##_t){0};              \
                                                                               \
        if (config == NULL)                                                    \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        const bbtc_status_e status =                                           \
            bbtc_eb_inertial_aerodynamic_provider_config_validate_##SUFFIX(   \
                config                                                         \
            );                                                                 \
                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                     \
            return status;                                                     \
                                                                               \
        out_provider->evaluate =                                               \
            bbtc_eb_inertial_aerodynamic_provider_callback_##SUFFIX;          \
        out_provider->context = config;                                        \
        return BBTC_STATUS_SUCCESS;                                            \
    }


BBTC_EB_DEFINE_INERTIAL_AERODYNAMIC_PROVIDER(float, float)
BBTC_EB_DEFINE_INERTIAL_AERODYNAMIC_PROVIDER(double, double)
BBTC_EB_DEFINE_INERTIAL_AERODYNAMIC_PROVIDER(long_double, long double)

#undef BBTC_EB_DEFINE_INERTIAL_AERODYNAMIC_PROVIDER

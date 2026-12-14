/**
 * @file
 * @brief EB4.6 independent validation of the complete rate-aware aerodynamic stack.
 *
 * EB4.6 is deliberately validation-only. This file adds no production
 * aerodynamic law, public API, propagated state, or numerical method. Instead,
 * it asks whether the already sealed EB4.1 through EB4.5 stack behaves like
 * independently derived physics when consumed through the sealed B10 provider
 * boundary and the sealed B11 fixed-step RK4 integrator.
 *
 * The strongest oracle in this file is a pure-roll damping problem. The
 * production trajectory traverses the real chain:
 *
 *     EB3 basic model
 *         -> EB4.2 legacy adapter
 *         + EB4.3 rotational damping
 *         -> EB4.4 ordered composition
 *         -> EB4.5 rate-aware inertial aerodynamic provider
 *         -> B10
 *         -> B11 RK4
 *
 * Expected roll rate and orientation are NOT produced by BBTC. They are
 * derived independently from the accepted equations:
 *
 *     p_hat = p*d/(2V)
 *     C_l   = C_l_p*p_hat
 *     M_x   = q_bar*S*d*C_l
 *     dp/dt = M_x/I_x
 *
 * For the frozen EB4.6 fixture:
 *
 *     rho = 2, V = 4, S = 2, d = 1, I_x = 2, C_l_p = -1
 *
 * which reduces to:
 *
 *     dp/dt = -2p
 *     p(t)  = exp(-2t)
 *
 * and:
 *
 *     theta(t) = (1 - exp(-2t))/2
 *     q_WB(t)  = (sin(theta/2), 0, 0, cos(theta/2))
 *
 * Three fresh one-second RK4 runs use h = 1/4, 1/8, and 1/16. Both roll-rate
 * and quaternion error must decrease by at least 10:1 at each refinement.
 *
 * Additional closure evidence proves:
 *
 * - nonzero static drag is exactly unchanged by an exact-zero damping layer;
 * - zero-density EB4.5 propagation is numerically identical to inertial vacuum;
 * - zero-speed rotation remains a hard failure through B10 and B11;
 * - B11 preserves failed caller state bit-for-bit;
 * - B7/B5/EB4.2 callback counts agree with RK4 stage structure;
 * - deterministic repeated propagation is exactly repeatable; and
 * - direct EB4.5 applicability survives while B10 intentionally exposes only
 *   the physical derivative.
 *
 * Float, double, and long double remain completely native. No expected value
 * is routed through double.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>


/**
 * @brief Define one complete native-family EB4.6 validation implementation.
 *
 * The macro exists because the accepted contract requires the same validation
 * evidence independently in float, double, and long double. Every scalar
 * constant, expected-value function, BBTC type, callback, and RK4 operation is
 * parameterized by the selected native family.
 *
 * The test intentionally distinguishes three kinds of comparison:
 *
 * 1. independently expected analytic values use 4096*epsilon scaled tolerance;
 * 2. symmetric physical invariants use the same scaled tolerance;
 * 3. equivalence/determinism requirements frozen as exact use native `==`.
 *
 * `memcmp()` is used only for the accepted B11 transactional failure guarantee,
 * where the contract explicitly requires bit-for-bit caller-state preservation.
 */
#define BBTC_TEST_DEFINE_RATE_AWARE_VALIDATION_FAMILY(                                                       \
    SUFFIX,                                                                                                  \
    SCALAR,                                                                                                  \
    EPSILON_VALUE,                                                                                           \
    EXP_FN,                                                                                                  \
    SIN_FN,                                                                                                  \
    COS_FN,                                                                                                  \
    FABS_FN,                                                                                                 \
    FMAX_FN                                                                                                  \
)                                                                                                            \
    typedef struct frame_context_##SUFFIX##_t                                                                \
    {                                                                                                        \
        size_t sample_count;                                                                                 \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t sample;                                                  \
    }                                                                                                        \
    frame_context_##SUFFIX##_t;                                                                              \
                                                                                                             \
                                                                                                             \
    typedef struct environment_context_##SUFFIX##_t                                                          \
    {                                                                                                        \
        size_t sample_count;                                                                                 \
        bbtc_eb_environment_sample_##SUFFIX##_t sample;                                                      \
    }                                                                                                        \
    environment_context_##SUFFIX##_t;                                                                        \
                                                                                                             \
                                                                                                             \
    typedef struct coefficient_context_##SUFFIX##_t                                                          \
    {                                                                                                        \
        size_t call_count;                                                                                   \
        bbtc_applicability_flags_t applicability_flags;                                                      \
    }                                                                                                        \
    coefficient_context_##SUFFIX##_t;                                                                        \
                                                                                                             \
                                                                                                             \
    typedef struct real_rate_chain_##SUFFIX##_t                                                              \
    {                                                                                                        \
        bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t basic_model;                                            \
        bbtc_eb_aerodynamic_coefficient_provider_##SUFFIX##_t legacy_provider;                               \
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_##SUFFIX##_t static_provider;                     \
        bbtc_eb_baseline_rotational_damping_model_##SUFFIX##_t damping_model;                                \
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_##SUFFIX##_t damping_provider;                    \
        bbtc_eb_body_rate_aerodynamic_coefficient_composition_##SUFFIX##_t composition;                      \
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_##SUFFIX##_t composed_provider;                   \
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t config;                         \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t b10_provider;                                         \
    }                                                                                                        \
    real_rate_chain_##SUFFIX##_t;                                                                            \
                                                                                                             \
                                                                                                             \
    /** Return a caller-configured B7 sample and count exactly one observation. */                           \
    static bbtc_status_e                                                                                     \
    sample_frame_##SUFFIX(                                                                                   \
        const void* const context,                                                                           \
        const bbtc_eb_vec3_##SUFFIX##_t* const position_reference_m,                                         \
        const SCALAR time_s,                                                                                 \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t* const out_sample                                        \
    )                                                                                                        \
    {                                                                                                        \
        (void)position_reference_m;                                                                          \
        (void)time_s;                                                                                        \
                                                                                                             \
        if (context == NULL || out_sample == NULL)                                                           \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        frame_context_##SUFFIX##_t* const frame =                                                            \
            (frame_context_##SUFFIX##_t*)context;                                                            \
        ++frame->sample_count;                                                                               \
        *out_sample = frame->sample;                                                                         \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Return a caller-configured B5 sample and count exactly one observation. */                           \
    static bbtc_status_e                                                                                     \
    sample_environment_##SUFFIX(                                                                             \
        const void* const context,                                                                           \
        const bbtc_eb_vec3_##SUFFIX##_t* const position_world_m,                                             \
        const SCALAR time_s,                                                                                 \
        bbtc_eb_environment_sample_##SUFFIX##_t* const out_sample                                            \
    )                                                                                                        \
    {                                                                                                        \
        (void)position_world_m;                                                                              \
        (void)time_s;                                                                                        \
                                                                                                             \
        if (context == NULL || out_sample == NULL)                                                           \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        environment_context_##SUFFIX##_t* const environment =                                                \
            (environment_context_##SUFFIX##_t*)context;                                                      \
        ++environment->sample_count;                                                                         \
        *out_sample = environment->sample;                                                                   \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /**                                                                                                      \
     * Return exact-zero coefficients while exposing callback count and a                                    \
     * caller-selected applicability mask. This is used only where the contract                              \
     * explicitly requires observable EB4.2 call counts or applicability behavior.                           \
     */                                                                                                      \
    static bbtc_status_e                                                                                     \
    observable_coefficient_provider_##SUFFIX(                                                                \
        const void* const context,                                                                           \
        const SCALAR mach_number,                                                                            \
        const bbtc_eb_aerodynamic_angles_##SUFFIX##_t* const angles,                                         \
        const bbtc_eb_dimensionless_body_rates_##SUFFIX##_t* const rates,                                    \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t* const out_result                                \
    )                                                                                                        \
    {                                                                                                        \
        (void)mach_number;                                                                                   \
        (void)angles;                                                                                        \
        (void)rates;                                                                                         \
                                                                                                             \
        if (context == NULL || out_result == NULL)                                                           \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        coefficient_context_##SUFFIX##_t* const coefficient =                                                \
            (coefficient_context_##SUFFIX##_t*)context;                                                      \
        ++coefficient->call_count;                                                                           \
                                                                                                             \
        *out_result =                                                                                        \
            (bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t){0};                                        \
        out_result->applicability_flags = coefficient->applicability_flags;                                  \
        return BBTC_STATUS_SUCCESS;                                                                          \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Build the frozen rigid projectile shared by the EB4.6 fixtures. */                                   \
    static bbtc_eb_projectile_properties_##SUFFIX##_t                                                        \
    projectile_##SUFFIX(void)                                                                                \
    {                                                                                                        \
        bbtc_eb_projectile_properties_##SUFFIX##_t projectile = {0};                                         \
        projectile.principal_inertia.moment_about_x_kg_m2 = (SCALAR)2;                                       \
        projectile.principal_inertia.moment_about_y_kg_m2 = (SCALAR)2;                                       \
        projectile.principal_inertia.moment_about_z_kg_m2 = (SCALAR)2;                                       \
        projectile.mass_kg = (SCALAR)2;                                                                      \
        projectile.reference_diameter_m = (SCALAR)1;                                                         \
        projectile.reference_area_m2 = (SCALAR)2;                                                            \
        return projectile;                                                                                   \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Build an identity-oriented axial state with caller-selected speed/spin. */                           \
    static bbtc_eb_rigid_body_state_##SUFFIX##_t                                                             \
    axial_state_##SUFFIX(                                                                                    \
        const SCALAR velocity_x,                                                                             \
        const SCALAR spin_x                                                                                  \
    )                                                                                                        \
    {                                                                                                        \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state = {0};                                                   \
        state.orientation_world_from_body.w = (SCALAR)1;                                                     \
        state.velocity_m_per_s.x = velocity_x;                                                               \
        state.angular_velocity_body_rad_per_s.x = spin_x;                                                    \
        return state;                                                                                        \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Construct the constant ordinary atmosphere used by positive-flow tests. */                           \
    static bbtc_eb_environment_sample_##SUFFIX##_t                                                           \
    ordinary_environment_##SUFFIX(void)                                                                      \
    {                                                                                                        \
        bbtc_eb_environment_sample_##SUFFIX##_t sample = {0};                                                \
        sample.temperature_k = (SCALAR)300;                                                                  \
        sample.absolute_pressure_pa = (SCALAR)0;                                                             \
        sample.air_density_kg_per_m3 = (SCALAR)2;                                                            \
        sample.speed_of_sound_m_per_s = (SCALAR)10;                                                          \
        return sample;                                                                                       \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Construct the exact-zero-density B5 structural-vacuum sample. */                                     \
    static bbtc_eb_environment_sample_##SUFFIX##_t                                                           \
    vacuum_environment_##SUFFIX(void)                                                                        \
    {                                                                                                        \
        bbtc_eb_environment_sample_##SUFFIX##_t sample = {0};                                                \
        sample.temperature_k = (SCALAR)300;                                                                  \
        sample.absolute_pressure_pa = (SCALAR)0;                                                             \
        sample.air_density_kg_per_m3 = (SCALAR)0;                                                            \
        sample.speed_of_sound_m_per_s = (SCALAR)0;                                                           \
        return sample;                                                                                       \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Independently privileged expected-value comparison from contract 76.12. */                           \
    static int                                                                                               \
    expected_close_##SUFFIX(                                                                                 \
        const SCALAR actual,                                                                                 \
        const SCALAR expected                                                                                \
    )                                                                                                        \
    {                                                                                                        \
        if (!isfinite(actual) || !isfinite(expected))                                                        \
            return 0;                                                                                        \
                                                                                                             \
        const SCALAR scale = FMAX_FN((SCALAR)1, FABS_FN(expected));                                          \
        const SCALAR tolerance =                                                                             \
            (SCALAR)4096 * (EPSILON_VALUE) * scale;                                                          \
        return FABS_FN(actual - expected) <= tolerance;                                                      \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Symmetric invariant comparison from contract 76.12. */                                               \
    static int                                                                                               \
    symmetric_close_##SUFFIX(                                                                                \
        const SCALAR a,                                                                                      \
        const SCALAR b                                                                                       \
    )                                                                                                        \
    {                                                                                                        \
        if (!isfinite(a) || !isfinite(b))                                                                    \
            return 0;                                                                                        \
                                                                                                             \
        const SCALAR scale =                                                                                 \
            FMAX_FN((SCALAR)1, FMAX_FN(FABS_FN(a), FABS_FN(b)));                                             \
        const SCALAR tolerance =                                                                             \
            (SCALAR)4096 * (EPSILON_VALUE) * scale;                                                          \
        return FABS_FN(a - b) <= tolerance;                                                                  \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Exact numeric B9 equality; padding and signed-zero representation are irrelevant. */                 \
    static int                                                                                               \
    derivative_equal_exact_##SUFFIX(                                                                         \
        const bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const a,                                     \
        const bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t* const b                                      \
    )                                                                                                        \
    {                                                                                                        \
        return a->orientation_world_from_body_derivative_per_s.x                                             \
                == b->orientation_world_from_body_derivative_per_s.x                                         \
            && a->orientation_world_from_body_derivative_per_s.y                                             \
                == b->orientation_world_from_body_derivative_per_s.y                                         \
            && a->orientation_world_from_body_derivative_per_s.z                                             \
                == b->orientation_world_from_body_derivative_per_s.z                                         \
            && a->orientation_world_from_body_derivative_per_s.w                                             \
                == b->orientation_world_from_body_derivative_per_s.w                                         \
            && a->position_derivative_reference_m_per_s.x                                                    \
                == b->position_derivative_reference_m_per_s.x                                                \
            && a->position_derivative_reference_m_per_s.y                                                    \
                == b->position_derivative_reference_m_per_s.y                                                \
            && a->position_derivative_reference_m_per_s.z                                                    \
                == b->position_derivative_reference_m_per_s.z                                                \
            && a->velocity_derivative_reference_m_per_s2.x                                                   \
                == b->velocity_derivative_reference_m_per_s2.x                                               \
            && a->velocity_derivative_reference_m_per_s2.y                                                   \
                == b->velocity_derivative_reference_m_per_s2.y                                               \
            && a->velocity_derivative_reference_m_per_s2.z                                                   \
                == b->velocity_derivative_reference_m_per_s2.z                                               \
            && a->angular_velocity_derivative_body_rad_per_s2.x                                              \
                == b->angular_velocity_derivative_body_rad_per_s2.x                                          \
            && a->angular_velocity_derivative_body_rad_per_s2.y                                              \
                == b->angular_velocity_derivative_body_rad_per_s2.y                                          \
            && a->angular_velocity_derivative_body_rad_per_s2.z                                              \
                == b->angular_velocity_derivative_body_rad_per_s2.z;                                         \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Exact numeric B2 equality; never compare structure padding for physical equality. */                 \
    static int                                                                                               \
    state_equal_exact_##SUFFIX(                                                                              \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const a,                                                \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const b                                                 \
    )                                                                                                        \
    {                                                                                                        \
        return a->orientation_world_from_body.x == b->orientation_world_from_body.x                          \
            && a->orientation_world_from_body.y == b->orientation_world_from_body.y                          \
            && a->orientation_world_from_body.z == b->orientation_world_from_body.z                          \
            && a->orientation_world_from_body.w == b->orientation_world_from_body.w                          \
            && a->position_m.x == b->position_m.x                                                            \
            && a->position_m.y == b->position_m.y                                                            \
            && a->position_m.z == b->position_m.z                                                            \
            && a->velocity_m_per_s.x == b->velocity_m_per_s.x                                                \
            && a->velocity_m_per_s.y == b->velocity_m_per_s.y                                                \
            && a->velocity_m_per_s.z == b->velocity_m_per_s.z                                                \
            && a->angular_velocity_body_rad_per_s.x                                                          \
                == b->angular_velocity_body_rad_per_s.x                                                      \
            && a->angular_velocity_body_rad_per_s.y                                                          \
                == b->angular_velocity_body_rad_per_s.y                                                      \
            && a->angular_velocity_body_rad_per_s.z                                                          \
                == b->angular_velocity_body_rad_per_s.z                                                      \
            && a->time_s == b->time_s;                                                                       \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /**                                                                                                      \
     * Build the real EB3 -> EB4.2 + EB4.3 -> EB4.4 -> EB4.5 provider chain.                                 \
     *                                                                                                       \
     * The chain is initialized in caller storage rather than returned by value because several              \
     * sealed provider descriptors intentionally borrow exact addresses of earlier members.                  \
     */                                                                                                      \
    static bbtc_status_e                                                                                     \
    initialize_real_chain_##SUFFIX(                                                                          \
        real_rate_chain_##SUFFIX##_t* const chain,                                                           \
        frame_context_##SUFFIX##_t* const frame,                                                             \
        environment_context_##SUFFIX##_t* const environment,                                                 \
        const SCALAR static_axial_coefficient,                                                               \
        const SCALAR roll_damping_derivative                                                                 \
    )                                                                                                        \
    {                                                                                                        \
        if (chain == NULL || frame == NULL || environment == NULL)                                           \
            return BBTC_STATUS_INVALID_ARGUMENT;                                                             \
                                                                                                             \
        *chain = (real_rate_chain_##SUFFIX##_t){0};                                                          \
                                                                                                             \
        chain->basic_model.zero_incidence_axial_force_coefficient =                                          \
            static_axial_coefficient;                                                                        \
        chain->basic_model.backward_minus_forward_axial_force_coefficient = (SCALAR)0;                       \
        chain->basic_model.transverse_force_slope_per_rad = (SCALAR)0;                                       \
        chain->basic_model.transverse_moment_slope_per_rad = (SCALAR)0;                                      \
        chain->basic_model.minimum_calibrated_mach = (SCALAR)0;                                              \
        chain->basic_model.maximum_calibrated_mach = (SCALAR)1;                                              \
        chain->basic_model.maximum_calibrated_incidence_rad = (SCALAR)1;                                     \
                                                                                                             \
        bbtc_status_e status =                                                                               \
            bbtc_eb_basic_aerodynamic_model_provider_bind_##SUFFIX(                                          \
                &chain->basic_model,                                                                         \
                &chain->legacy_provider                                                                      \
            );                                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        status = bbtc_eb_body_rate_aerodynamic_coefficient_provider_bind_legacy_##SUFFIX(                    \
            &chain->legacy_provider,                                                                         \
            &chain->static_provider                                                                          \
        );                                                                                                   \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        chain->damping_model.roll_damping_derivative = roll_damping_derivative;                              \
        chain->damping_model.pitch_damping_derivative = (SCALAR)0;                                           \
        chain->damping_model.yaw_damping_derivative = (SCALAR)0;                                             \
        chain->damping_model.minimum_calibrated_mach = (SCALAR)0;                                            \
        chain->damping_model.maximum_calibrated_mach = (SCALAR)1;                                            \
        chain->damping_model.maximum_calibrated_incidence_rad = (SCALAR)1;                                   \
        chain->damping_model.maximum_calibrated_absolute_spin_rate_parameter = (SCALAR)1;                    \
        chain->damping_model.maximum_calibrated_absolute_pitch_rate_parameter = (SCALAR)1;                   \
        chain->damping_model.maximum_calibrated_absolute_yaw_rate_parameter = (SCALAR)1;                     \
                                                                                                             \
        status = bbtc_eb_baseline_rotational_damping_model_provider_bind_##SUFFIX(                           \
            &chain->damping_model,                                                                           \
            &chain->damping_provider                                                                         \
        );                                                                                                   \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        chain->composition.first_provider = chain->static_provider;                                          \
        chain->composition.second_provider = chain->damping_provider;                                        \
                                                                                                             \
        status =                                                                                             \
            bbtc_eb_body_rate_aerodynamic_coefficient_composition_provider_bind_##SUFFIX(                    \
                &chain->composition,                                                                         \
                &chain->composed_provider                                                                    \
            );                                                                                               \
        if (status != BBTC_STATUS_SUCCESS)                                                                   \
            return status;                                                                                   \
                                                                                                             \
        chain->config.projectile = projectile_##SUFFIX();                                                    \
        chain->config.reference_frame_provider.sample = sample_frame_##SUFFIX;                               \
        chain->config.reference_frame_provider.context = frame;                                              \
        chain->config.environment_provider.sample = sample_environment_##SUFFIX;                             \
        chain->config.environment_provider.context = environment;                                            \
        chain->config.body_rate_aerodynamic_coefficient_provider =                                           \
            chain->composed_provider;                                                                        \
                                                                                                             \
        return bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                               \
            &chain->config,                                                                                  \
            &chain->b10_provider                                                                             \
        );                                                                                                   \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /**                                                                                                      \
     * Run one fresh analytic damping propagation and return the final p/q errors.                           \
     * Every intermediate state is also checked against dissipative and invariant requirements.              \
     */                                                                                                      \
    static int                                                                                               \
    run_analytic_refinement_##SUFFIX(                                                                        \
        const SCALAR step_s,                                                                                 \
        const size_t step_count,                                                                             \
        SCALAR* const out_p_error,                                                                           \
        SCALAR* const out_q_error                                                                            \
    )                                                                                                        \
    {                                                                                                        \
        frame_context_##SUFFIX##_t frame = {0};                                                              \
        environment_context_##SUFFIX##_t environment = {0};                                                  \
        environment.sample = ordinary_environment_##SUFFIX();                                                \
                                                                                                             \
        real_rate_chain_##SUFFIX##_t chain = {0};                                                            \
        if (initialize_real_chain_##SUFFIX(                                                                  \
                &chain,                                                                                      \
                &frame,                                                                                      \
                &environment,                                                                                \
                (SCALAR)0,                                                                                   \
                (SCALAR)-1                                                                                   \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state =                                                        \
            axial_state_##SUFFIX((SCALAR)4, (SCALAR)1);                                                      \
        SCALAR previous_p = state.angular_velocity_body_rad_per_s.x;                                         \
        SCALAR previous_energy = previous_p * previous_p;                                                    \
                                                                                                             \
        for (size_t i = 0; i < step_count; ++i)                                                              \
        {                                                                                                    \
            if (bbtc_eb_rk4_step_##SUFFIX(                                                                   \
                    &chain.b10_provider,                                                                     \
                    step_s,                                                                                  \
                    &state                                                                                   \
                ) != BBTC_STATUS_SUCCESS)                                                                    \
            {                                                                                                \
                return EXIT_FAILURE;                                                                         \
            }                                                                                                \
                                                                                                             \
            const SCALAR p = state.angular_velocity_body_rad_per_s.x;                                        \
            const SCALAR energy = p * p;                                                                     \
                                                                                                             \
            if (!(p > (SCALAR)0 && p < previous_p && energy < previous_energy)                               \
                || !expected_close_##SUFFIX(state.velocity_m_per_s.x, (SCALAR)4)                             \
                || !expected_close_##SUFFIX(state.velocity_m_per_s.y, (SCALAR)0)                             \
                || !expected_close_##SUFFIX(state.velocity_m_per_s.z, (SCALAR)0)                             \
                || !expected_close_##SUFFIX(state.position_m.y, (SCALAR)0)                                   \
                || !expected_close_##SUFFIX(state.position_m.z, (SCALAR)0)                                   \
                || !expected_close_##SUFFIX(                                                                 \
                    state.angular_velocity_body_rad_per_s.y,                                                 \
                    (SCALAR)0                                                                                \
                )                                                                                            \
                || !expected_close_##SUFFIX(                                                                 \
                    state.angular_velocity_body_rad_per_s.z,                                                 \
                    (SCALAR)0                                                                                \
                )                                                                                            \
                || !expected_close_##SUFFIX(                                                                 \
                    state.orientation_world_from_body.y,                                                     \
                    (SCALAR)0                                                                                \
                )                                                                                            \
                || !expected_close_##SUFFIX(                                                                 \
                    state.orientation_world_from_body.z,                                                     \
                    (SCALAR)0                                                                                \
                )                                                                                            \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(&state)                                        \
                    != BBTC_STATUS_SUCCESS)                                                                  \
            {                                                                                                \
                return EXIT_FAILURE;                                                                         \
            }                                                                                                \
                                                                                                             \
            previous_p = p;                                                                                  \
            previous_energy = energy;                                                                        \
        }                                                                                                    \
                                                                                                             \
        if (frame.sample_count != (size_t)4 * step_count                                                     \
            || environment.sample_count != (size_t)4 * step_count)                                           \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        const SCALAR exact_p = EXP_FN((SCALAR)-2);                                                           \
        const SCALAR theta = ((SCALAR)1 - exact_p) / (SCALAR)2;                                              \
        const SCALAR exact_qx = SIN_FN(theta / (SCALAR)2);                                                   \
        const SCALAR exact_qw = COS_FN(theta / (SCALAR)2);                                                   \
                                                                                                             \
        *out_p_error = FABS_FN(                                                                              \
            state.angular_velocity_body_rad_per_s.x - exact_p                                                \
        );                                                                                                   \
        *out_q_error = FMAX_FN(                                                                              \
            FABS_FN(state.orientation_world_from_body.x - exact_qx),                                         \
            FABS_FN(state.orientation_world_from_body.w - exact_qw)                                          \
        );                                                                                                   \
                                                                                                             \
        if (!isfinite(*out_p_error) || !isfinite(*out_q_error)                                               \
            || !(*out_p_error > (SCALAR)0)                                                                   \
            || !(*out_q_error > (SCALAR)0)                                                                   \
            || !expected_close_##SUFFIX(state.position_m.x, (SCALAR)4))                                      \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        return EXIT_SUCCESS;                                                                                 \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Validate independent p and quaternion convergence at three RK4 refinements. */                       \
    static int                                                                                               \
    test_analytic_convergence_##SUFFIX(void)                                                                 \
    {                                                                                                        \
        SCALAR p_error[3] = {0};                                                                             \
        SCALAR q_error[3] = {0};                                                                             \
                                                                                                             \
        if (run_analytic_refinement_##SUFFIX(                                                                \
                (SCALAR)0.25, (size_t)4, &p_error[0], &q_error[0]                                            \
            ) != EXIT_SUCCESS                                                                                \
            || run_analytic_refinement_##SUFFIX(                                                             \
                (SCALAR)0.125, (size_t)8, &p_error[1], &q_error[1]                                           \
            ) != EXIT_SUCCESS                                                                                \
            || run_analytic_refinement_##SUFFIX(                                                             \
                (SCALAR)0.0625, (size_t)16, &p_error[2], &q_error[2]                                         \
            ) != EXIT_SUCCESS)                                                                               \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        return p_error[0] > p_error[1] && p_error[1] > p_error[2]                                            \
                && p_error[0] / p_error[1] >= (SCALAR)10                                                     \
                && p_error[1] / p_error[2] >= (SCALAR)10                                                     \
                && q_error[0] > q_error[1] && q_error[1] > q_error[2]                                        \
                && q_error[0] / q_error[1] >= (SCALAR)10                                                     \
                && q_error[1] / q_error[2] >= (SCALAR)10                                                     \
            ? EXIT_SUCCESS                                                                                   \
            : EXIT_FAILURE;                                                                                  \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Validate dissipative mirror symmetry for equal-and-opposite initial spin. */                         \
    static int                                                                                               \
    test_spin_mirror_##SUFFIX(void)                                                                          \
    {                                                                                                        \
        frame_context_##SUFFIX##_t positive_frame = {0};                                                     \
        frame_context_##SUFFIX##_t negative_frame = {0};                                                     \
        environment_context_##SUFFIX##_t positive_environment = {0};                                         \
        environment_context_##SUFFIX##_t negative_environment = {0};                                         \
        positive_environment.sample = ordinary_environment_##SUFFIX();                                       \
        negative_environment.sample = ordinary_environment_##SUFFIX();                                       \
                                                                                                             \
        real_rate_chain_##SUFFIX##_t positive_chain = {0};                                                   \
        real_rate_chain_##SUFFIX##_t negative_chain = {0};                                                   \
        if (initialize_real_chain_##SUFFIX(                                                                  \
                &positive_chain, &positive_frame, &positive_environment,                                     \
                (SCALAR)0, (SCALAR)-1                                                                        \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || initialize_real_chain_##SUFFIX(                                                               \
                &negative_chain, &negative_frame, &negative_environment,                                     \
                (SCALAR)0, (SCALAR)-1                                                                        \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t positive =                                                     \
            axial_state_##SUFFIX((SCALAR)4, (SCALAR)1);                                                      \
        bbtc_eb_rigid_body_state_##SUFFIX##_t negative =                                                     \
            axial_state_##SUFFIX((SCALAR)4, (SCALAR)-1);                                                     \
                                                                                                             \
        SCALAR previous_positive_abs = (SCALAR)1;                                                            \
        SCALAR previous_negative_abs = (SCALAR)1;                                                            \
        SCALAR previous_positive_energy = (SCALAR)1;                                                         \
        SCALAR previous_negative_energy = (SCALAR)1;                                                         \
                                                                                                             \
        for (size_t i = 0; i < (size_t)8; ++i)                                                               \
        {                                                                                                    \
            if (bbtc_eb_rk4_step_##SUFFIX(                                                                   \
                    &positive_chain.b10_provider, (SCALAR)0.125, &positive                                   \
                ) != BBTC_STATUS_SUCCESS                                                                     \
                || bbtc_eb_rk4_step_##SUFFIX(                                                                \
                    &negative_chain.b10_provider, (SCALAR)0.125, &negative                                   \
                ) != BBTC_STATUS_SUCCESS)                                                                    \
            {                                                                                                \
                return EXIT_FAILURE;                                                                         \
            }                                                                                                \
                                                                                                             \
            const SCALAR positive_abs =                                                                      \
                FABS_FN(positive.angular_velocity_body_rad_per_s.x);                                         \
            const SCALAR negative_abs =                                                                      \
                FABS_FN(negative.angular_velocity_body_rad_per_s.x);                                         \
            const SCALAR positive_energy = positive_abs * positive_abs;                                      \
            const SCALAR negative_energy = negative_abs * negative_abs;                                      \
                                                                                                             \
            if (!(positive.angular_velocity_body_rad_per_s.x > (SCALAR)0)                                    \
                || !(negative.angular_velocity_body_rad_per_s.x < (SCALAR)0)                                 \
                || !(positive_abs < previous_positive_abs)                                                   \
                || !(negative_abs < previous_negative_abs)                                                   \
                || !(positive_energy < previous_positive_energy)                                             \
                || !(negative_energy < previous_negative_energy)                                             \
                || !symmetric_close_##SUFFIX(                                                                \
                    positive.position_m.x, negative.position_m.x                                             \
                )                                                                                            \
                || !symmetric_close_##SUFFIX(                                                                \
                    positive.velocity_m_per_s.x, negative.velocity_m_per_s.x                                 \
                )                                                                                            \
                || !symmetric_close_##SUFFIX(                                                                \
                    positive.angular_velocity_body_rad_per_s.x,                                              \
                    -negative.angular_velocity_body_rad_per_s.x                                              \
                )                                                                                            \
                || !symmetric_close_##SUFFIX(                                                                \
                    positive.orientation_world_from_body.x,                                                  \
                    -negative.orientation_world_from_body.x                                                  \
                )                                                                                            \
                || !symmetric_close_##SUFFIX(                                                                \
                    positive.orientation_world_from_body.w,                                                  \
                    negative.orientation_world_from_body.w                                                   \
                )                                                                                            \
                || !(positive.orientation_world_from_body.w > (SCALAR)0)                                     \
                || !(negative.orientation_world_from_body.w > (SCALAR)0)                                     \
                || !expected_close_##SUFFIX(positive.orientation_world_from_body.y, (SCALAR)0)               \
                || !expected_close_##SUFFIX(positive.orientation_world_from_body.z, (SCALAR)0)               \
                || !expected_close_##SUFFIX(negative.orientation_world_from_body.y, (SCALAR)0)               \
                || !expected_close_##SUFFIX(negative.orientation_world_from_body.z, (SCALAR)0)               \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(&positive)                                     \
                    != BBTC_STATUS_SUCCESS                                                                   \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(&negative)                                     \
                    != BBTC_STATUS_SUCCESS)                                                                  \
            {                                                                                                \
                return EXIT_FAILURE;                                                                         \
            }                                                                                                \
                                                                                                             \
            previous_positive_abs = positive_abs;                                                            \
            previous_negative_abs = negative_abs;                                                            \
            previous_positive_energy = positive_energy;                                                      \
            previous_negative_energy = negative_energy;                                                      \
        }                                                                                                    \
                                                                                                             \
        return EXIT_SUCCESS;                                                                                 \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /**                                                                                                      \
     * Prove EB4.5 reduces exactly to EB3.5 with real nonzero static drag and                                \
     * exact-zero EB4.3 damping. The nonzero body spin forces EB4.1 to do real work.                         \
     */                                                                                                      \
    static int                                                                                               \
    test_zero_damping_equivalence_##SUFFIX(void)                                                             \
    {                                                                                                        \
        frame_context_##SUFFIX##_t frame = {0};                                                              \
        environment_context_##SUFFIX##_t environment = {0};                                                  \
        environment.sample = ordinary_environment_##SUFFIX();                                                \
                                                                                                             \
        real_rate_chain_##SUFFIX##_t rate_chain = {0};                                                       \
        if (initialize_real_chain_##SUFFIX(                                                                  \
                &rate_chain, &frame, &environment, (SCALAR)-0.5, (SCALAR)0                                   \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t legacy_config = {0};                       \
        legacy_config.projectile = rate_chain.config.projectile;                                             \
        legacy_config.constant_force_moment = rate_chain.config.constant_force_moment;                       \
        legacy_config.reference_frame_provider = rate_chain.config.reference_frame_provider;                 \
        legacy_config.environment_provider = rate_chain.config.environment_provider;                         \
        legacy_config.aerodynamic_coefficient_provider = rate_chain.legacy_provider;                         \
                                                                                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t initial =                                                      \
            axial_state_##SUFFIX((SCALAR)4, (SCALAR)1);                                                      \
        bbtc_eb_inertial_aerodynamic_result_##SUFFIX##_t legacy_direct = {0};                                \
        bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t rate_direct = {0};                       \
                                                                                                             \
        if (bbtc_eb_inertial_aerodynamic_evaluate_##SUFFIX(                                                  \
                &legacy_config, &initial, &legacy_direct                                                     \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                    \
                &rate_chain.config, &initial, &rate_direct                                                   \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || !derivative_equal_exact_##SUFFIX(                                                             \
                &legacy_direct.derivative, &rate_direct.derivative                                           \
            )                                                                                                \
            || legacy_direct.applicability_flags != rate_direct.applicability_flags)                         \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t legacy_b10 = {0};                                     \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(                                             \
                &legacy_config, &legacy_b10                                                                  \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t legacy_state = initial;                                        \
        bbtc_eb_rigid_body_state_##SUFFIX##_t rate_state = initial;                                          \
                                                                                                             \
        for (size_t i = 0; i < (size_t)8; ++i)                                                               \
        {                                                                                                    \
            if (bbtc_eb_rk4_step_##SUFFIX(                                                                   \
                    &legacy_b10, (SCALAR)0.125, &legacy_state                                                \
                ) != BBTC_STATUS_SUCCESS                                                                     \
                || bbtc_eb_rk4_step_##SUFFIX(                                                                \
                    &rate_chain.b10_provider, (SCALAR)0.125, &rate_state                                     \
                ) != BBTC_STATUS_SUCCESS                                                                     \
                || !state_equal_exact_##SUFFIX(&legacy_state, &rate_state))                                  \
            {                                                                                                \
                return EXIT_FAILURE;                                                                         \
            }                                                                                                \
        }                                                                                                    \
                                                                                                             \
        return EXIT_SUCCESS;                                                                                 \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /**                                                                                                      \
     * Compare EB4.5 zero-density structural propagation against sealed inertial vacuum.                     \
     * Nonzero gravity, force, moment, translation, and spin ensure this is not a zero-state test.           \
     */                                                                                                      \
    static int                                                                                               \
    test_vacuum_equivalence_##SUFFIX(void)                                                                   \
    {                                                                                                        \
        frame_context_##SUFFIX##_t rate_frame = {0};                                                         \
        frame_context_##SUFFIX##_t vacuum_frame = {0};                                                       \
        rate_frame.sample.gravitational_acceleration_reference_m_per_s2.x = (SCALAR)0.5;                     \
        vacuum_frame.sample = rate_frame.sample;                                                             \
                                                                                                             \
        environment_context_##SUFFIX##_t environment = {0};                                                  \
        environment.sample = vacuum_environment_##SUFFIX();                                                  \
                                                                                                             \
        coefficient_context_##SUFFIX##_t coefficient = {0};                                                  \
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_##SUFFIX##_t rate_provider =                      \
        {                                                                                                    \
            .evaluate = observable_coefficient_provider_##SUFFIX,                                            \
            .context = &coefficient                                                                          \
        };                                                                                                   \
                                                                                                             \
        bbtc_eb_force_moment_##SUFFIX##_t load = {0};                                                        \
        load.applied_force_reference_n.x = (SCALAR)1;                                                        \
        load.applied_moment_body_n_m.x = (SCALAR)0.25;                                                       \
                                                                                                             \
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t rate_config = {0};              \
        rate_config.projectile = projectile_##SUFFIX();                                                      \
        rate_config.constant_force_moment = load;                                                            \
        rate_config.reference_frame_provider.sample = sample_frame_##SUFFIX;                                 \
        rate_config.reference_frame_provider.context = &rate_frame;                                          \
        rate_config.environment_provider.sample = sample_environment_##SUFFIX;                               \
        rate_config.environment_provider.context = &environment;                                             \
        rate_config.body_rate_aerodynamic_coefficient_provider = rate_provider;                              \
                                                                                                             \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t rate_b10 = {0};                                       \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                                  \
                &rate_config, &rate_b10                                                                      \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_inertial_vacuum_provider_config_##SUFFIX##_t vacuum_config = {0};                            \
        vacuum_config.projectile = rate_config.projectile;                                                   \
        vacuum_config.constant_force_moment = load;                                                          \
        vacuum_config.reference_frame_provider.sample = sample_frame_##SUFFIX;                               \
        vacuum_config.reference_frame_provider.context = &vacuum_frame;                                      \
                                                                                                             \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t vacuum_b10 = {0};                                     \
        if (bbtc_eb_inertial_vacuum_provider_bind_##SUFFIX(                                                  \
                &vacuum_config, &vacuum_b10                                                                  \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t rate_state =                                                   \
            axial_state_##SUFFIX((SCALAR)3, (SCALAR)0.5);                                                    \
        bbtc_eb_rigid_body_state_##SUFFIX##_t vacuum_state = rate_state;                                     \
                                                                                                             \
        for (size_t i = 0; i < (size_t)4; ++i)                                                               \
        {                                                                                                    \
            if (bbtc_eb_rk4_step_##SUFFIX(                                                                   \
                    &rate_b10, (SCALAR)0.125, &rate_state                                                    \
                ) != BBTC_STATUS_SUCCESS                                                                     \
                || bbtc_eb_rk4_step_##SUFFIX(                                                                \
                    &vacuum_b10, (SCALAR)0.125, &vacuum_state                                                \
                ) != BBTC_STATUS_SUCCESS                                                                     \
                || !state_equal_exact_##SUFFIX(&rate_state, &vacuum_state))                                  \
            {                                                                                                \
                return EXIT_FAILURE;                                                                         \
            }                                                                                                \
        }                                                                                                    \
                                                                                                             \
        return rate_frame.sample_count == (size_t)16                                                         \
                && environment.sample_count == (size_t)16                                                    \
                && coefficient.call_count == (size_t)0                                                       \
            ? EXIT_SUCCESS                                                                                   \
            : EXIT_FAILURE;                                                                                  \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Validate the EB4.5 unsupported zero-speed rotation condition through B10 and B11. */                 \
    static int                                                                                               \
    test_unsupported_zero_speed_rotation_##SUFFIX(void)                                                      \
    {                                                                                                        \
        frame_context_##SUFFIX##_t frame = {0};                                                              \
        environment_context_##SUFFIX##_t environment = {0};                                                  \
        environment.sample = ordinary_environment_##SUFFIX();                                                \
        environment.sample.air_velocity_world_m_per_s.x = (SCALAR)1;                                         \
                                                                                                             \
        coefficient_context_##SUFFIX##_t coefficient = {0};                                                  \
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_##SUFFIX##_t rate_provider =                      \
        {                                                                                                    \
            .evaluate = observable_coefficient_provider_##SUFFIX,                                            \
            .context = &coefficient                                                                          \
        };                                                                                                   \
                                                                                                             \
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t config = {0};                   \
        config.projectile = projectile_##SUFFIX();                                                           \
        config.reference_frame_provider.sample = sample_frame_##SUFFIX;                                      \
        config.reference_frame_provider.context = &frame;                                                    \
        config.environment_provider.sample = sample_environment_##SUFFIX;                                    \
        config.environment_provider.context = &environment;                                                  \
        config.body_rate_aerodynamic_coefficient_provider = rate_provider;                                   \
                                                                                                             \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t b10 = {0};                                            \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                                  \
                &config, &b10                                                                                \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state =                                                        \
            axial_state_##SUFFIX((SCALAR)1, (SCALAR)1);                                                      \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t before = state;                                          \
                                                                                                             \
        const bbtc_status_e status = bbtc_eb_rk4_step_##SUFFIX(                                              \
            &b10, (SCALAR)0.125, &state                                                                      \
        );                                                                                                   \
                                                                                                             \
        return status == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION                                             \
                && memcmp(&state, &before, sizeof(state)) == 0                                               \
                && frame.sample_count == (size_t)1                                                           \
                && environment.sample_count == (size_t)1                                                     \
                && coefficient.call_count == (size_t)0                                                       \
            ? EXIT_SUCCESS                                                                                   \
            : EXIT_FAILURE;                                                                                  \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /**                                                                                                      \
     * Validate ordinary four-stage callback counts, direct applicability, B10 derivative                    \
     * equivalence, and deterministic repeated propagation with fresh contexts.                              \
     */                                                                                                      \
    static int                                                                                               \
    test_observability_and_determinism_##SUFFIX(void)                                                        \
    {                                                                                                        \
        frame_context_##SUFFIX##_t frame_a = {0};                                                            \
        frame_context_##SUFFIX##_t frame_b = {0};                                                            \
        environment_context_##SUFFIX##_t environment_a = {0};                                                \
        environment_context_##SUFFIX##_t environment_b = {0};                                                \
        environment_a.sample = ordinary_environment_##SUFFIX();                                              \
        environment_b.sample = ordinary_environment_##SUFFIX();                                              \
                                                                                                             \
        coefficient_context_##SUFFIX##_t coefficient_a =                                                     \
        {                                                                                                    \
            .applicability_flags = BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED                          \
        };                                                                                                   \
        coefficient_context_##SUFFIX##_t coefficient_b = coefficient_a;                                      \
                                                                                                             \
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_##SUFFIX##_t provider_a =                         \
        {                                                                                                    \
            .evaluate = observable_coefficient_provider_##SUFFIX,                                            \
            .context = &coefficient_a                                                                        \
        };                                                                                                   \
        bbtc_eb_body_rate_aerodynamic_coefficient_provider_##SUFFIX##_t provider_b =                         \
        {                                                                                                    \
            .evaluate = observable_coefficient_provider_##SUFFIX,                                            \
            .context = &coefficient_b                                                                        \
        };                                                                                                   \
                                                                                                             \
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t config_a = {0};                 \
        bbtc_eb_rate_aware_inertial_aerodynamic_provider_config_##SUFFIX##_t config_b = {0};                 \
        config_a.projectile = projectile_##SUFFIX();                                                         \
        config_b.projectile = config_a.projectile;                                                           \
        config_a.reference_frame_provider.sample = sample_frame_##SUFFIX;                                    \
        config_b.reference_frame_provider.sample = sample_frame_##SUFFIX;                                    \
        config_a.reference_frame_provider.context = &frame_a;                                                \
        config_b.reference_frame_provider.context = &frame_b;                                                \
        config_a.environment_provider.sample = sample_environment_##SUFFIX;                                  \
        config_b.environment_provider.sample = sample_environment_##SUFFIX;                                  \
        config_a.environment_provider.context = &environment_a;                                              \
        config_b.environment_provider.context = &environment_b;                                              \
        config_a.body_rate_aerodynamic_coefficient_provider = provider_a;                                    \
        config_b.body_rate_aerodynamic_coefficient_provider = provider_b;                                    \
                                                                                                             \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t request =                                                \
            axial_state_##SUFFIX((SCALAR)4, (SCALAR)0);                                                      \
        bbtc_eb_rate_aware_inertial_aerodynamic_result_##SUFFIX##_t direct = {0};                            \
                                                                                                             \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_evaluate_##SUFFIX(                                       \
                &config_a, &request, &direct                                                                 \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || direct.applicability_flags                                                                    \
                != BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED)                                         \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t b10_a = {0};                                          \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t b10_b = {0};                                          \
        if (bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                                  \
                &config_a, &b10_a                                                                            \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || bbtc_eb_rate_aware_inertial_aerodynamic_provider_bind_##SUFFIX(                               \
                &config_b, &b10_b                                                                            \
            ) != BBTC_STATUS_SUCCESS)                                                                        \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        bbtc_eb_rigid_body_state_derivative_##SUFFIX##_t dispatched = {0};                                   \
        if (bbtc_eb_state_derivative_provider_evaluate_##SUFFIX(                                             \
                &b10_a, &request, &dispatched                                                                \
            ) != BBTC_STATUS_SUCCESS                                                                         \
            || !derivative_equal_exact_##SUFFIX(&direct.derivative, &dispatched))                            \
        {                                                                                                    \
            return EXIT_FAILURE;                                                                             \
        }                                                                                                    \
                                                                                                             \
        frame_a.sample_count = 0;                                                                            \
        environment_a.sample_count = 0;                                                                      \
        coefficient_a.call_count = 0;                                                                        \
        frame_b.sample_count = 0;                                                                            \
        environment_b.sample_count = 0;                                                                      \
        coefficient_b.call_count = 0;                                                                        \
                                                                                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state_a = request;                                             \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state_b = request;                                             \
                                                                                                             \
        for (size_t i = 0; i < (size_t)3; ++i)                                                               \
        {                                                                                                    \
            if (bbtc_eb_rk4_step_##SUFFIX(&b10_a, (SCALAR)0.125, &state_a)                                   \
                    != BBTC_STATUS_SUCCESS                                                                   \
                || bbtc_eb_rk4_step_##SUFFIX(&b10_b, (SCALAR)0.125, &state_b)                                \
                    != BBTC_STATUS_SUCCESS)                                                                  \
            {                                                                                                \
                return EXIT_FAILURE;                                                                         \
            }                                                                                                \
        }                                                                                                    \
                                                                                                             \
        return state_equal_exact_##SUFFIX(&state_a, &state_b)                                                \
                && frame_a.sample_count == (size_t)12                                                        \
                && environment_a.sample_count == (size_t)12                                                  \
                && coefficient_a.call_count == (size_t)12                                                    \
                && frame_b.sample_count == (size_t)12                                                        \
                && environment_b.sample_count == (size_t)12                                                  \
                && coefficient_b.call_count == (size_t)12                                                    \
            ? EXIT_SUCCESS                                                                                   \
            : EXIT_FAILURE;                                                                                  \
    }                                                                                                        \
                                                                                                             \
                                                                                                             \
    /** Run the complete accepted EB4.6 evidence set for one scalar family. */                               \
    static int                                                                                               \
    test_family_##SUFFIX(void)                                                                               \
    {                                                                                                        \
        if (test_analytic_convergence_##SUFFIX() != EXIT_SUCCESS)                                            \
            return EXIT_FAILURE;                                                                             \
        if (test_spin_mirror_##SUFFIX() != EXIT_SUCCESS)                                                     \
            return EXIT_FAILURE;                                                                             \
        if (test_zero_damping_equivalence_##SUFFIX() != EXIT_SUCCESS)                                        \
            return EXIT_FAILURE;                                                                             \
        if (test_vacuum_equivalence_##SUFFIX() != EXIT_SUCCESS)                                              \
            return EXIT_FAILURE;                                                                             \
        if (test_unsupported_zero_speed_rotation_##SUFFIX() != EXIT_SUCCESS)                                 \
            return EXIT_FAILURE;                                                                             \
        return test_observability_and_determinism_##SUFFIX();                                                \
    }


BBTC_TEST_DEFINE_RATE_AWARE_VALIDATION_FAMILY(
    float,
    float,
    FLT_EPSILON,
    expf,
    sinf,
    cosf,
    fabsf,
    fmaxf
)

BBTC_TEST_DEFINE_RATE_AWARE_VALIDATION_FAMILY(
    double,
    double,
    DBL_EPSILON,
    exp,
    sin,
    cos,
    fabs,
    fmax
)

BBTC_TEST_DEFINE_RATE_AWARE_VALIDATION_FAMILY(
    long_double,
    long double,
    LDBL_EPSILON,
    expl,
    sinl,
    cosl,
    fabsl,
    fmaxl
)

#undef BBTC_TEST_DEFINE_RATE_AWARE_VALIDATION_FAMILY


int
main(void)
{
    if (test_family_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_family_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_family_long_double();
}

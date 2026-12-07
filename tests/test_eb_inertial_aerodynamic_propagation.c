/**
 * @file
 * @brief EB3.6 independent aerodynamic propagation and invariant validation.
 *
 * EB3.6 is intentionally a validation-only milestone. This file does not
 * define a new aerodynamic law or a new propagation API. Instead, it treats
 * the already sealed EB3.5 composition as the system under test and asks a
 * more important integration-level question:
 *
 *     "When B11 repeatedly integrates derivatives supplied through the
 *      complete EB3.5 path, does the resulting trajectory agree with physics
 *      that can be derived independently of BBTC's aerodynamic implementation?"
 *
 * The complete production chain exercised by the analytic oracles is:
 *
 *     B11 classical fixed-step RK4
 *         -> B10 state-derivative provider
 *             -> EB3.5 inertial aerodynamic composition
 *                 -> B7 reference-frame sample
 *                 -> B5 environment sample
 *                 -> EB2.1 projectile-relative air
 *                 -> EB3.1 body-relative air
 *                 -> EB3.2 aerodynamic angles
 *                 -> EB3.5 generic coefficient provider
 *                     -> sealed EB3.3 basic-model adapter
 *                 -> EB3.4 dimensional aerodynamic load
 *                 -> B8 constant/aerodynamic load composition
 *                 -> EB1.1 inertial rigid-body derivative
 *
 * The expected trajectory is NOT produced by any BBTC aerodynamic evaluator.
 * It is derived directly from the ordinary differential equation for one
 * dimension of quadratic drag.
 *
 * With stationary air, constant density rho, reference area S, projectile
 * mass m, and constant negative axial coefficient C_X:
 *
 *     F_x = q S C_X
 *
 * where:
 *
 *     q = 1/2 rho u^2
 *
 * and positive u is the projectile velocity relative to the air.
 *
 * Newton's second law therefore gives:
 *
 *     m du/dt = (1/2) rho u^2 S C_X
 *
 * or:
 *
 *     du/dt = -k u^2
 *
 * with:
 *
 *     k = -rho S C_X / (2m) > 0
 *
 * Separating variables gives:
 *
 *     du/u^2 = -k dt
 *
 * and therefore:
 *
 *     u(t) = u0 / (1 + k u0 t)
 *
 * Integrating position gives:
 *
 *     x(t) = x0 + log(1 + k u0 t) / k
 *
 * For air moving uniformly at reference-frame velocity w along the same axis:
 *
 *     v = w + u
 *
 * so:
 *
 *     x(t) =
 *         x0
 *         + w t
 *         + log(1 + k u0 t) / k
 *
 * EB3.6 freezes:
 *
 *     m     = 2 kg
 *     rho   = 2 kg/m^3
 *     S     = 2 m^2
 *     C_X   = -0.5
 *
 * which gives:
 *
 *     k = 0.5 1/m
 *
 * For u0 = 4 m/s and t = 1 s:
 *
 *     u(1) = 4/3 m/s
 *     x(1) = 2 log(3) m
 *
 * With moving air w = 1 m/s and initial inertial velocity v0 = 5 m/s:
 *
 *     u0   = 4 m/s
 *     v(1) = 7/3 m/s
 *     x(1) = 1 + 2 log(3) m
 *
 * These closed-form results are the independent analytic oracle. The test
 * evaluates them using logf(), log(), or logl() in the same scalar family as
 * the numerical trajectory. Float and long double are never routed through
 * double.
 *
 * Three fresh one-second propagations use h = 0.5, 0.25, and 0.125 seconds.
 * For a fourth-order RK method, sufficiently smooth problems should exhibit
 * approximately sixteenfold global-error reduction when the step is halved.
 * The accepted EB3.6 contract deliberately requires only 10:1 so that the
 * validation remains strong while avoiding dependence on accidental rounding
 * details of one toolchain or scalar representation.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


/**
 * @brief The two independent one-dimensional analytic propagation oracles.
 *
 * Both cases have the same initial projectile-relative-air speed. They differ
 * only in the inertial velocity of the surrounding air, allowing the moving-air
 * oracle to validate that EB2.1-relative velocity propagates correctly through
 * the complete EB3.5 path rather than merely validating stationary drag.
 */
typedef enum aerodynamic_oracle_e
{
    AERODYNAMIC_ORACLE_STATIONARY_AIR = 0,
    AERODYNAMIC_ORACLE_MOVING_AIR = 1
}
aerodynamic_oracle_e;


/**
 * @brief Define the native-family test infrastructure and analytic oracles.
 *
 * This macro is deliberately parameterized by every scalar-sensitive facility
 * used by the validation. That keeps float, double, and long double on separate
 * native execution paths while avoiding three nearly identical thousand-line
 * test implementations.
 *
 * No SCALAR value is converted to double. Every constant, transcendental
 * function, machine epsilon, BBTC type, callback, binder, validator, and RK4
 * step operation belongs to the selected native family.
 */
#define BBTC_TEST_DEFINE_ANALYTIC_FAMILY(                                      \
    SUFFIX,                                                                    \
    SCALAR,                                                                    \
    ZERO,                                                                      \
    ONE,                                                                       \
    TWO,                                                                       \
    THREE,                                                                     \
    FOUR,                                                                      \
    FIVE,                                                                      \
    TEN,                                                                       \
    HALF,                                                                      \
    QUARTER,                                                                   \
    EIGHTH,                                                                    \
    EPSILON_VALUE,                                                             \
    FABS_FN,                                                                   \
    FMAX_FN,                                                                   \
    LOG_FN                                                                     \
)                                                                              \
    typedef struct frame_context_##SUFFIX##_t                                  \
    {                                                                          \
        size_t sample_count;                                                   \
    }                                                                          \
    frame_context_##SUFFIX##_t;                                                \
                                                                               \
                                                                               \
    typedef struct environment_context_##SUFFIX##_t                            \
    {                                                                          \
        size_t sample_count;                                                   \
        bbtc_eb_vec3_##SUFFIX##_t air_velocity_world_m_per_s;                 \
    }                                                                          \
    environment_context_##SUFFIX##_t;                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Return the inertial, zero-gravity B7 sample used by the oracle.  \
     *                                                                          \
     * The sample counter is observational only. It cannot influence the      \
     * returned physics. B11 invokes the EB3.5 B10 provider four times for     \
     * every successful RK4 step, so this counter also independently proves    \
     * the expected four-stage sampling behavior.                               \
     */                                                                        \
    static bbtc_status_e                                                       \
    sample_frame_##SUFFIX(                                                     \
        const void* const context,                                             \
        const bbtc_eb_vec3_##SUFFIX##_t* const position_reference_m,          \
        const SCALAR time_s,                                                   \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t* const out_sample         \
    )                                                                          \
    {                                                                          \
        (void)position_reference_m;                                            \
        (void)time_s;                                                          \
                                                                               \
        if (context == NULL || out_sample == NULL)                             \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        frame_context_##SUFFIX##_t* const frame =                              \
            (frame_context_##SUFFIX##_t*)context;                              \
                                                                               \
        ++frame->sample_count;                                                 \
                                                                               \
        /*                                                                     \
         * The all-zero B6 sample is the frozen inertial, nonrotating,         \
         * nonaccelerating, zero-gravity reference frame.                      \
         */                                                                    \
        *out_sample =                                                          \
            (bbtc_eb_reference_frame_sample_##SUFFIX##_t){0};                 \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Return one constant B4 atmosphere for the analytic oracle.       \
     *                                                                          \
     * Density and sound speed are deliberately simple finite values. The      \
     * basic model is Mach-independent physically, but Mach remains part of    \
     * the provider boundary and is kept inside its frozen calibration domain. \
     */                                                                        \
    static bbtc_status_e                                                       \
    sample_environment_##SUFFIX(                                               \
        const void* const context,                                             \
        const bbtc_eb_vec3_##SUFFIX##_t* const position_world_m,              \
        const SCALAR time_s,                                                   \
        bbtc_eb_environment_sample_##SUFFIX##_t* const out_sample             \
    )                                                                          \
    {                                                                          \
        (void)position_world_m;                                                \
        (void)time_s;                                                          \
                                                                               \
        if (context == NULL || out_sample == NULL)                             \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        environment_context_##SUFFIX##_t* const environment =                  \
            (environment_context_##SUFFIX##_t*)context;                        \
                                                                               \
        ++environment->sample_count;                                           \
                                                                               \
        *out_sample =                                                          \
            (bbtc_eb_environment_sample_##SUFFIX##_t){0};                     \
                                                                               \
        out_sample->air_velocity_world_m_per_s =                               \
            environment->air_velocity_world_m_per_s;                           \
        out_sample->temperature_k = ONE;                                       \
        out_sample->absolute_pressure_pa = ZERO;                               \
        out_sample->air_density_kg_per_m3 = TWO;                               \
        out_sample->speed_of_sound_m_per_s = TEN;                              \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Construct the exact rigid-projectile fixture from contract 64.3. \
     */                                                                        \
    static bbtc_eb_projectile_properties_##SUFFIX##_t                          \
    projectile_##SUFFIX(void)                                                  \
    {                                                                          \
        bbtc_eb_projectile_properties_##SUFFIX##_t projectile = {0};          \
                                                                               \
        projectile.principal_inertia.moment_about_x_kg_m2 = TWO;              \
        projectile.principal_inertia.moment_about_y_kg_m2 = TWO;              \
        projectile.principal_inertia.moment_about_z_kg_m2 = TWO;              \
        projectile.mass_kg = TWO;                                              \
        projectile.reference_diameter_m = ONE;                                 \
        projectile.reference_area_m2 = TWO;                                    \
                                                                               \
        return projectile;                                                     \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Construct the sealed EB3.3 zero-incidence axial model.           \
     *                                                                          \
     * Only C_X is active. Transverse force and moment slopes are exact zero,  \
     * so an exactly axial state must remain translationally one-dimensional   \
     * and rotationally motionless.                                            \
     */                                                                        \
    static bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t                        \
    axial_model_##SUFFIX(void)                                                 \
    {                                                                          \
        bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t model = {0};             \
                                                                               \
        model.zero_incidence_axial_force_coefficient = -HALF;                 \
        model.backward_minus_forward_axial_force_coefficient = ZERO;          \
        model.transverse_force_slope_per_rad = ZERO;                           \
        model.transverse_moment_slope_per_rad = ZERO;                          \
        model.minimum_calibrated_mach = ZERO;                                  \
        model.maximum_calibrated_mach = ONE;                                   \
        model.maximum_calibrated_incidence_rad = ONE;                          \
                                                                               \
        return model;                                                          \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Apply the accepted expected-value tolerance in native precision. \
     */                                                                        \
    static int                                                                 \
    expected_close_##SUFFIX(                                                   \
        const SCALAR actual,                                                   \
        const SCALAR expected                                                  \
    )                                                                          \
    {                                                                          \
        if (!isfinite(actual) || !isfinite(expected))                          \
            return 0;                                                          \
                                                                               \
        const SCALAR scale =                                                   \
            FMAX_FN(ONE, FABS_FN(expected));                                   \
        const SCALAR tolerance =                                               \
            (SCALAR)4096 * (EPSILON_VALUE) * scale;                            \
                                                                               \
        return FABS_FN(actual - expected) <= tolerance;                        \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Verify the zero-moment rotational invariant after one RK4 step.  \
     *                                                                          \
     * Because the axial model generates no aerodynamic moment and the initial \
     * angular velocity is zero, the exact orientation is identity and body    \
     * angular velocity remains zero. B11's quaternion normalization must not   \
     * manufacture rotational motion.                                          \
     */                                                                        \
    static int                                                                 \
    rotational_invariants_##SUFFIX(                                            \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const state              \
    )                                                                          \
    {                                                                          \
        return expected_close_##SUFFIX(                                        \
                    state->orientation_world_from_body.x,                      \
                    ZERO                                                       \
                )                                                              \
                && expected_close_##SUFFIX(                                    \
                    state->orientation_world_from_body.y,                      \
                    ZERO                                                       \
                )                                                              \
                && expected_close_##SUFFIX(                                    \
                    state->orientation_world_from_body.z,                      \
                    ZERO                                                       \
                )                                                              \
                && expected_close_##SUFFIX(                                    \
                    state->orientation_world_from_body.w,                      \
                    ONE                                                        \
                )                                                              \
                && expected_close_##SUFFIX(                                    \
                    state->angular_velocity_body_rad_per_s.x,                  \
                    ZERO                                                       \
                )                                                              \
                && expected_close_##SUFFIX(                                    \
                    state->angular_velocity_body_rad_per_s.y,                  \
                    ZERO                                                       \
                )                                                              \
                && expected_close_##SUFFIX(                                    \
                    state->angular_velocity_body_rad_per_s.z,                  \
                    ZERO                                                       \
                );                                                             \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Execute one complete analytic EB3.6 propagation run.             \
     *                                                                          \
     * This helper deliberately binds the EB3.3 model through the public       \
     * basic-model adapter and then binds the complete EB3.5 configuration to  \
     * B10. It therefore cannot accidentally validate the older EB2 constant-  \
     * drag composition instead of the provider-driven EB3.5 architecture.     \
     *                                                                          \
     * In addition to final analytic error, every accepted RK4 step checks the \
     * invariants whose violation would reveal a qualitatively wrong physical  \
     * trajectory even if the final endpoint happened to look reasonable.      \
     */                                                                        \
    static int                                                                 \
    run_analytic_oracle_##SUFFIX(                                              \
        const aerodynamic_oracle_e oracle,                                     \
        const SCALAR step_s,                                                   \
        const size_t step_count,                                               \
        SCALAR* const out_error                                                \
    )                                                                          \
    {                                                                          \
        if (out_error == NULL)                                                 \
            return EXIT_FAILURE;                                               \
                                                                               \
        *out_error = ZERO;                                                     \
                                                                               \
        frame_context_##SUFFIX##_t frame = {0};                               \
        environment_context_##SUFFIX##_t environment = {0};                   \
        bbtc_eb_rigid_body_state_##SUFFIX##_t state = {0};                    \
                                                                               \
        state.orientation_world_from_body.w = ONE;                             \
                                                                               \
        switch (oracle)                                                        \
        {                                                                      \
            case AERODYNAMIC_ORACLE_STATIONARY_AIR:                           \
                state.velocity_m_per_s.x = FOUR;                               \
                break;                                                         \
                                                                               \
            case AERODYNAMIC_ORACLE_MOVING_AIR:                               \
                state.velocity_m_per_s.x = FIVE;                               \
                environment.air_velocity_world_m_per_s.x = ONE;               \
                break;                                                         \
                                                                               \
            default:                                                           \
                return EXIT_FAILURE;                                           \
        }                                                                      \
                                                                               \
        const bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t model =            \
            axial_model_##SUFFIX();                                            \
                                                                               \
        bbtc_eb_aerodynamic_coefficient_provider_##SUFFIX##_t                  \
            coefficient_provider = {0};                                        \
                                                                               \
        if (bbtc_eb_basic_aerodynamic_model_provider_bind_##SUFFIX(           \
                &model,                                                        \
                &coefficient_provider                                          \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t config =    \
            {0};                                                               \
                                                                               \
        config.projectile = projectile_##SUFFIX();                             \
        config.reference_frame_provider.sample = sample_frame_##SUFFIX;       \
        config.reference_frame_provider.context = &frame;                      \
        config.environment_provider.sample = sample_environment_##SUFFIX;     \
        config.environment_provider.context = &environment;                    \
        config.aerodynamic_coefficient_provider = coefficient_provider;        \
                                                                               \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t provider = {0};        \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &config,                                                       \
                &provider                                                      \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        SCALAR previous_speed = state.velocity_m_per_s.x;                      \
        SCALAR previous_relative_speed =                                       \
            state.velocity_m_per_s.x                                           \
            - environment.air_velocity_world_m_per_s.x;                        \
        SCALAR previous_kinetic_energy =                                       \
            HALF                                                               \
            * config.projectile.mass_kg                                        \
            * previous_speed                                                   \
            * previous_speed;                                                  \
                                                                               \
        for (size_t step = 0; step < step_count; ++step)                      \
        {                                                                      \
            if (bbtc_eb_rk4_step_##SUFFIX(                                    \
                    &provider,                                                 \
                    step_s,                                                    \
                    &state                                                     \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            if (bbtc_eb_rigid_body_state_validate_##SUFFIX(&state)            \
                    != BBTC_STATUS_SUCCESS                                    \
                || !rotational_invariants_##SUFFIX(&state)                    \
                || !expected_close_##SUFFIX(state.position_m.y, ZERO)          \
                || !expected_close_##SUFFIX(state.position_m.z, ZERO)          \
                || !expected_close_##SUFFIX(                                   \
                    state.velocity_m_per_s.y,                                  \
                    ZERO                                                       \
                )                                                              \
                || !expected_close_##SUFFIX(                                   \
                    state.velocity_m_per_s.z,                                  \
                    ZERO                                                       \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const SCALAR relative_speed =                                      \
                state.velocity_m_per_s.x                                       \
                - environment.air_velocity_world_m_per_s.x;                    \
                                                                               \
            if (!(relative_speed > ZERO)                                      \
                || !(relative_speed < previous_relative_speed))               \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            if (oracle == AERODYNAMIC_ORACLE_STATIONARY_AIR)                  \
            {                                                                  \
                const SCALAR kinetic_energy =                                  \
                    HALF                                                       \
                    * config.projectile.mass_kg                                \
                    * state.velocity_m_per_s.x                                 \
                    * state.velocity_m_per_s.x;                                \
                                                                               \
                if (!(state.velocity_m_per_s.x > ZERO)                        \
                    || !(state.velocity_m_per_s.x < previous_speed)            \
                    || !(kinetic_energy < previous_kinetic_energy))            \
                {                                                              \
                    return EXIT_FAILURE;                                       \
                }                                                              \
                                                                               \
                previous_speed = state.velocity_m_per_s.x;                     \
                previous_kinetic_energy = kinetic_energy;                      \
            }                                                                  \
                                                                               \
            previous_relative_speed = relative_speed;                          \
        }                                                                      \
                                                                               \
        if (frame.sample_count != 4 * step_count                              \
            || environment.sample_count != 4 * step_count)                    \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        const SCALAR exact_x =                                                 \
            oracle == AERODYNAMIC_ORACLE_STATIONARY_AIR                       \
                ? TWO * LOG_FN(THREE)                                         \
                : ONE + TWO * LOG_FN(THREE);                                  \
                                                                               \
        const SCALAR exact_vx =                                                \
            oracle == AERODYNAMIC_ORACLE_STATIONARY_AIR                       \
                ? FOUR / THREE                                                \
                : ONE + FOUR / THREE;                                         \
                                                                               \
        const SCALAR error =                                                   \
            FMAX_FN(                                                           \
                FABS_FN(state.position_m.x - exact_x),                         \
                FABS_FN(state.velocity_m_per_s.x - exact_vx)                  \
            );                                                                 \
                                                                               \
        if (!isfinite(error)                                                   \
            || !(error > ZERO)                                                \
            || !expected_close_##SUFFIX(                                      \
                state.time_s,                                                  \
                ONE                                                            \
            ))                                                                 \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        *out_error = error;                                                    \
        return EXIT_SUCCESS;                                                   \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Verify the accepted three-level RK4 convergence requirement.     \
     *                                                                          \
     * The three runs begin from freshly constructed physical state and fresh  \
     * provider contexts. This prevents history or a previous integration from \
     * contaminating the measured convergence sequence.                         \
     */                                                                        \
    static int                                                                 \
    verify_convergence_##SUFFIX(const aerodynamic_oracle_e oracle)             \
    {                                                                          \
        SCALAR error_h0 = ZERO;                                                \
        SCALAR error_h1 = ZERO;                                                \
        SCALAR error_h2 = ZERO;                                                \
                                                                               \
        if (run_analytic_oracle_##SUFFIX(                                      \
                oracle,                                                        \
                HALF,                                                          \
                2,                                                             \
                &error_h0                                                      \
            ) != EXIT_SUCCESS                                                 \
            || run_analytic_oracle_##SUFFIX(                                  \
                oracle,                                                        \
                QUARTER,                                                       \
                4,                                                             \
                &error_h1                                                      \
            ) != EXIT_SUCCESS                                                 \
            || run_analytic_oracle_##SUFFIX(                                  \
                oracle,                                                        \
                EIGHTH,                                                        \
                8,                                                             \
                &error_h2                                                      \
            ) != EXIT_SUCCESS)                                                \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        if (!(error_h0 > error_h1)                                            \
            || !(error_h1 > error_h2)                                         \
            || !(error_h0 / error_h1 >= TEN)                                  \
            || !(error_h1 / error_h2 >= TEN))                                 \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Run both independent axial analytic oracles for one family.      \
     */                                                                        \
    static int                                                                 \
    test_analytic_oracles_##SUFFIX(void)                                       \
    {                                                                          \
        return verify_convergence_##SUFFIX(                                    \
                    AERODYNAMIC_ORACLE_STATIONARY_AIR                         \
                ) == EXIT_SUCCESS                                              \
                && verify_convergence_##SUFFIX(                                \
                    AERODYNAMIC_ORACLE_MOVING_AIR                             \
                ) == EXIT_SUCCESS                                              \
            ? EXIT_SUCCESS                                                     \
            : EXIT_FAILURE;                                                    \
    }


BBTC_TEST_DEFINE_ANALYTIC_FAMILY(
    float,
    float,
    0.0f,
    1.0f,
    2.0f,
    3.0f,
    4.0f,
    5.0f,
    10.0f,
    0.5f,
    0.25f,
    0.125f,
    FLT_EPSILON,
    fabsf,
    fmaxf,
    logf
)

BBTC_TEST_DEFINE_ANALYTIC_FAMILY(
    double,
    double,
    0.0,
    1.0,
    2.0,
    3.0,
    4.0,
    5.0,
    10.0,
    0.5,
    0.25,
    0.125,
    DBL_EPSILON,
    fabs,
    fmax,
    log
)

BBTC_TEST_DEFINE_ANALYTIC_FAMILY(
    long_double,
    long double,
    0.0L,
    1.0L,
    2.0L,
    3.0L,
    4.0L,
    5.0L,
    10.0L,
    0.5L,
    0.25L,
    0.125L,
    LDBL_EPSILON,
    fabsl,
    fmaxl,
    logl
)

#undef BBTC_TEST_DEFINE_ANALYTIC_FAMILY



/*****************************************************************************/
/* Structural-zero propagation equivalence                                   */
/*****************************************************************************/

/**
 * @brief Define the EB3.6 structural-zero validation for one scalar family.
 *
 * EB3.5 contains a deliberately structural aerodynamic fast path:
 *
 *     rho == 0
 *
 * or:
 *
 *     projectile-relative-air speed == 0
 *
 * causes the coefficient provider and EB3.4 aerodynamic-load generation to be
 * skipped.
 *
 * The important physical requirement is not merely that the resulting
 * aerodynamic load is zero. The complete EB3.5 propagation must reduce to the
 * same rigid-body dynamics as the independently sealed EB1.2 inertial-vacuum
 * provider while all non-aerodynamic physics remains active.
 *
 * This fixture therefore uses all of the following simultaneously:
 *
 * - nonzero translational velocity, so the relative-air speed is nonzero;
 * - exact zero density, making density the structural-zero selector;
 * - nonzero gravitational acceleration;
 * - nonzero constant reference-frame force; and
 * - nonzero constant body-frame moment.
 *
 * The moment is especially useful because it forces the quaternion and angular
 * velocity to evolve. Exact agreement consequently covers the complete B2
 * state rather than only position and linear velocity.
 *
 * Both paths consume the same projectile data and equivalent B7/B8 physical
 * values. After every completed RK4 step we compare each named state scalar
 * with native `==`.
 *
 * This is intentionally stronger than a tolerance comparison. If EB3.5 really
 * has reduced to the same EB1.1 physical derivative as the vacuum provider,
 * then the extra B5 and relative-air bookkeeping must not perturb any number
 * that enters RK4 arithmetic.
 *
 * Structure object representations are never compared with memcmp(). Padding
 * bytes are implementation details, not physics.
 */
#define BBTC_TEST_DEFINE_STRUCTURAL_ZERO_FAMILY(                               \
    SUFFIX,                                                                    \
    SCALAR,                                                                    \
    ZERO,                                                                      \
    ONE,                                                                       \
    TWO,                                                                       \
    FOUR,                                                                      \
    EIGHTH                                                                     \
)                                                                              \
    typedef struct structural_frame_context_##SUFFIX##_t                       \
    {                                                                          \
        size_t sample_count;                                                   \
        bbtc_eb_vec3_##SUFFIX##_t gravity_reference_m_per_s2;                 \
    }                                                                          \
    structural_frame_context_##SUFFIX##_t;                                     \
                                                                               \
                                                                               \
    typedef struct structural_environment_context_##SUFFIX##_t                 \
    {                                                                          \
        size_t sample_count;                                                   \
    }                                                                          \
    structural_environment_context_##SUFFIX##_t;                               \
                                                                               \
                                                                               \
    typedef struct structural_coefficient_context_##SUFFIX##_t                 \
    {                                                                          \
        size_t sample_count;                                                   \
    }                                                                          \
    structural_coefficient_context_##SUFFIX##_t;                               \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Sample the common nonzero-gravity inertial B7 field.             \
     *                                                                          \
     * The two provider paths receive separate counters so their exact B7      \
     * invocation counts can be proved independently, but both contexts carry  \
     * identical physical gravity values.                                      \
     */                                                                        \
    static bbtc_status_e                                                       \
    structural_frame_sample_##SUFFIX(                                          \
        const void* const context,                                             \
        const bbtc_eb_vec3_##SUFFIX##_t* const position_reference_m,          \
        const SCALAR time_s,                                                   \
        bbtc_eb_reference_frame_sample_##SUFFIX##_t* const out_sample         \
    )                                                                          \
    {                                                                          \
        (void)position_reference_m;                                            \
        (void)time_s;                                                          \
                                                                               \
        if (context == NULL || out_sample == NULL)                             \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        structural_frame_context_##SUFFIX##_t* const frame =                  \
            (structural_frame_context_##SUFFIX##_t*)context;                  \
                                                                               \
        ++frame->sample_count;                                                 \
                                                                               \
        *out_sample =                                                          \
            (bbtc_eb_reference_frame_sample_##SUFFIX##_t){0};                 \
                                                                               \
        out_sample->gravitational_acceleration_reference_m_per_s2 =           \
            frame->gravity_reference_m_per_s2;                                 \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Return exact vacuum while retaining nonzero relative-air speed.  \
     *                                                                          \
     * Temperature remains positive so the B4 sample is valid. Pressure,      \
     * density, and sound speed are the exact vacuum triple accepted by the    \
     * sealed environment contract. The projectile itself still moves through  \
     * the reference frame, so EB2.1 reports nonzero relative-air speed before \
     * EB3.5 selects its rho==0 structural branch.                              \
     */                                                                        \
    static bbtc_status_e                                                       \
    structural_environment_sample_##SUFFIX(                                    \
        const void* const context,                                             \
        const bbtc_eb_vec3_##SUFFIX##_t* const position_world_m,              \
        const SCALAR time_s,                                                   \
        bbtc_eb_environment_sample_##SUFFIX##_t* const out_sample             \
    )                                                                          \
    {                                                                          \
        (void)position_world_m;                                                \
        (void)time_s;                                                          \
                                                                               \
        if (context == NULL || out_sample == NULL)                             \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        structural_environment_context_##SUFFIX##_t* const environment =      \
            (structural_environment_context_##SUFFIX##_t*)context;            \
                                                                               \
        ++environment->sample_count;                                           \
                                                                               \
        *out_sample =                                                          \
            (bbtc_eb_environment_sample_##SUFFIX##_t){0};                     \
                                                                               \
        out_sample->temperature_k = ONE;                                       \
        out_sample->absolute_pressure_pa = ZERO;                               \
        out_sample->air_density_kg_per_m3 = ZERO;                              \
        out_sample->speed_of_sound_m_per_s = ZERO;                             \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Observable coefficient callback that must never be reached.      \
     *                                                                          \
     * Returning a valid fully initialized zero result makes the fixture       \
     * diagnostically useful: if EB3.5 accidentally calls this function, the  \
     * numerical trajectory may still complete, but the invocation counter    \
     * exposes the structural-fast-path violation unambiguously.               \
     */                                                                        \
    static bbtc_status_e                                                       \
    structural_coefficient_evaluate_##SUFFIX(                                  \
        const void* const context,                                             \
        const SCALAR mach_number,                                              \
        const bbtc_eb_aerodynamic_angles_##SUFFIX##_t* const angles,          \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t* const out_result \
    )                                                                          \
    {                                                                          \
        (void)mach_number;                                                     \
        (void)angles;                                                          \
                                                                               \
        if (context == NULL || out_result == NULL)                             \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        structural_coefficient_context_##SUFFIX##_t* const coefficients =     \
            (structural_coefficient_context_##SUFFIX##_t*)context;            \
                                                                               \
        ++coefficients->sample_count;                                          \
                                                                               \
        *out_result =                                                          \
            (bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t){0};         \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Compare every explicit B2 state scalar using native equality.    \
     *                                                                          \
     * Positive and negative zero intentionally compare equal, matching the    \
     * accepted EB3.6 contract. No structure padding participates.             \
     */                                                                        \
    static int                                                                 \
    structural_state_equal_##SUFFIX(                                           \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const left,              \
        const bbtc_eb_rigid_body_state_##SUFFIX##_t* const right              \
    )                                                                          \
    {                                                                          \
        return left->orientation_world_from_body.x                            \
                    == right->orientation_world_from_body.x                    \
                && left->orientation_world_from_body.y                        \
                    == right->orientation_world_from_body.y                    \
                && left->orientation_world_from_body.z                        \
                    == right->orientation_world_from_body.z                    \
                && left->orientation_world_from_body.w                        \
                    == right->orientation_world_from_body.w                    \
                && left->position_m.x == right->position_m.x                  \
                && left->position_m.y == right->position_m.y                  \
                && left->position_m.z == right->position_m.z                  \
                && left->velocity_m_per_s.x == right->velocity_m_per_s.x      \
                && left->velocity_m_per_s.y == right->velocity_m_per_s.y      \
                && left->velocity_m_per_s.z == right->velocity_m_per_s.z      \
                && left->angular_velocity_body_rad_per_s.x                    \
                    == right->angular_velocity_body_rad_per_s.x                \
                && left->angular_velocity_body_rad_per_s.y                    \
                    == right->angular_velocity_body_rad_per_s.y                \
                && left->angular_velocity_body_rad_per_s.z                    \
                    == right->angular_velocity_body_rad_per_s.z                \
                && left->time_s == right->time_s;                              \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Validate structural-zero EB3.5 against sealed EB1.2 propagation.\
     *                                                                          \
     * The physical fixture deliberately produces both translational and       \
     * rotational evolution:                                                   \
     *                                                                          \
     *     gravity_R.z = +1 m/s^2                                              \
     *     constant force_R.x = +2 N                                           \
     *     constant moment_B.y = +2 N*m                                        \
     *                                                                          \
     * With the common m=2 kg and I_y=2 kg*m^2 projectile this contributes a  \
     * +1 m/s^2 force acceleration in X and +1 rad/s^2 initial pitch angular  \
     * acceleration, in addition to gravity.                                   \
     *                                                                          \
     * Eight h=0.125 s steps cover one second. After EACH paired successful    \
     * step, the complete state must be numerically identical.                 \
     */                                                                        \
    static int                                                                 \
    test_structural_zero_equivalence_##SUFFIX(void)                            \
    {                                                                          \
        structural_frame_context_##SUFFIX##_t aerodynamic_frame = {0};        \
        structural_frame_context_##SUFFIX##_t vacuum_frame = {0};             \
        structural_environment_context_##SUFFIX##_t environment = {0};        \
        structural_coefficient_context_##SUFFIX##_t coefficients = {0};       \
                                                                               \
        aerodynamic_frame.gravity_reference_m_per_s2.z = ONE;                 \
        vacuum_frame.gravity_reference_m_per_s2.z = ONE;                      \
                                                                               \
        const bbtc_eb_projectile_properties_##SUFFIX##_t projectile =         \
            projectile_##SUFFIX();                                             \
                                                                               \
        bbtc_eb_force_moment_##SUFFIX##_t constant_load = {0};                \
        constant_load.applied_force_reference_n.x = TWO;                      \
        constant_load.applied_moment_body_n_m.y = TWO;                        \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            aerodynamic_config = {0};                                          \
                                                                               \
        aerodynamic_config.projectile = projectile;                            \
        aerodynamic_config.constant_force_moment = constant_load;              \
        aerodynamic_config.reference_frame_provider.sample =                  \
            structural_frame_sample_##SUFFIX;                                 \
        aerodynamic_config.reference_frame_provider.context =                 \
            &aerodynamic_frame;                                                \
        aerodynamic_config.environment_provider.sample =                      \
            structural_environment_sample_##SUFFIX;                           \
        aerodynamic_config.environment_provider.context = &environment;       \
        aerodynamic_config.aerodynamic_coefficient_provider.evaluate =        \
            structural_coefficient_evaluate_##SUFFIX;                         \
        aerodynamic_config.aerodynamic_coefficient_provider.context =         \
            &coefficients;                                                     \
                                                                               \
        bbtc_eb_inertial_vacuum_provider_config_##SUFFIX##_t vacuum_config =  \
            {0};                                                               \
                                                                               \
        vacuum_config.projectile = projectile;                                 \
        vacuum_config.constant_force_moment = constant_load;                   \
        vacuum_config.reference_frame_provider.sample =                       \
            structural_frame_sample_##SUFFIX;                                 \
        vacuum_config.reference_frame_provider.context = &vacuum_frame;       \
                                                                               \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t                        \
            aerodynamic_provider = {0};                                        \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t vacuum_provider = {0}; \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &aerodynamic_config,                                           \
                &aerodynamic_provider                                          \
            ) != BBTC_STATUS_SUCCESS                                          \
            || bbtc_eb_inertial_vacuum_provider_bind_##SUFFIX(                \
                &vacuum_config,                                                \
                &vacuum_provider                                               \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t aerodynamic_state = {0};        \
        aerodynamic_state.orientation_world_from_body.w = ONE;                \
        aerodynamic_state.velocity_m_per_s.x = FOUR;                          \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t vacuum_state =                  \
            aerodynamic_state;                                                 \
                                                                               \
        for (size_t step = 0; step < 8; ++step)                              \
        {                                                                      \
            if (bbtc_eb_rk4_step_##SUFFIX(                                    \
                    &aerodynamic_provider,                                     \
                    EIGHTH,                                                    \
                    &aerodynamic_state                                         \
                ) != BBTC_STATUS_SUCCESS                                      \
                || bbtc_eb_rk4_step_##SUFFIX(                                \
                    &vacuum_provider,                                          \
                    EIGHTH,                                                    \
                    &vacuum_state                                              \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const size_t expected_stage_count = 4 * (step + 1);               \
                                                                               \
            if (aerodynamic_frame.sample_count != expected_stage_count        \
                || environment.sample_count != expected_stage_count            \
                || vacuum_frame.sample_count != expected_stage_count           \
                || coefficients.sample_count != 0                             \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(                \
                    &aerodynamic_state                                         \
                ) != BBTC_STATUS_SUCCESS                                      \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(                \
                    &vacuum_state                                              \
                ) != BBTC_STATUS_SUCCESS                                      \
                || !structural_state_equal_##SUFFIX(                          \
                    &aerodynamic_state,                                        \
                    &vacuum_state                                              \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * These checks ensure the supposedly "interesting" fixture actually  \
         * generated translation and rotation. Otherwise an exact-equality    \
         * result could be technically correct but scientifically weak.        \
         */                                                                    \
        if (!(aerodynamic_state.position_m.x > ZERO)                          \
            || !(aerodynamic_state.position_m.z > ZERO)                       \
            || !(aerodynamic_state.velocity_m_per_s.x > FOUR)                 \
            || !(aerodynamic_state.velocity_m_per_s.z > ZERO)                 \
            || !(aerodynamic_state.angular_velocity_body_rad_per_s.y > ZERO)  \
            || aerodynamic_state.orientation_world_from_body.y == ZERO)       \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_STRUCTURAL_ZERO_FAMILY(
    float,
    float,
    0.0f,
    1.0f,
    2.0f,
    4.0f,
    0.125f
)

BBTC_TEST_DEFINE_STRUCTURAL_ZERO_FAMILY(
    double,
    double,
    0.0,
    1.0,
    2.0,
    4.0,
    0.125
)

BBTC_TEST_DEFINE_STRUCTURAL_ZERO_FAMILY(
    long_double,
    long double,
    0.0L,
    1.0L,
    2.0L,
    4.0L,
    0.125L
)

#undef BBTC_TEST_DEFINE_STRUCTURAL_ZERO_FAMILY



/*****************************************************************************/
/* Proper-rotation covariance                                                 */
/*****************************************************************************/

/**
 * @brief Define the proper-rotation covariance proof for one scalar family.
 *
 * A physical law expressed in body and reference coordinates must not change
 * merely because we represent the same physical axial configuration after a
 * proper rotation.
 *
 * The reference trajectory begins with:
 *
 *     q_WB = (0, 0, 0, 1)
 *     v_R  = (+4, 0, 0)
 *
 * so body +X and reference +X coincide.
 *
 * The rotated trajectory begins with:
 *
 *     q_WB = (0, 0, 1, 0)
 *     v_R  = (-4, 0, 0)
 *
 * The second quaternion is the exact active Hamilton rotation by pi about
 * reference +Z. It maps:
 *
 *     body +X -> reference -X
 *
 * Therefore the rotated projectile's reference-frame velocity of -4 m/s is
 * still a positive +4 m/s velocity when expressed in its own body +X axis.
 *
 * Both trajectories consequently present the identical body-frame airflow to
 * the sealed EB3.3 model:
 *
 *     alpha = 0
 *     beta  = 0
 *     C_X   = -0.5
 *
 * The aerodynamic force is the same body-X force in the two runs. EB3.4 must
 * rotate that body force into opposite reference-X directions:
 *
 *     reference run: aerodynamic force points -X
 *     rotated run:   aerodynamic force points +X
 *
 * Thus the trajectories must remain mirror images about the reference origin.
 *
 * This is stronger than checking one force evaluation. The proof passes
 * through EB3.1 body-flow transformation, EB3.2 angles, the EB3.3 provider
 * adapter, EB3.4 force rotation, EB1.1 dynamics, B10 dispatch, and repeated
 * B11 RK4 integration.
 */
#define BBTC_TEST_DEFINE_ROTATION_COVARIANCE_FAMILY(                           \
    SUFFIX,                                                                    \
    SCALAR,                                                                    \
    ZERO,                                                                      \
    ONE,                                                                       \
    FOUR,                                                                      \
    EIGHTH,                                                                    \
    EPSILON_VALUE,                                                             \
    FABS_FN,                                                                   \
    FMAX_FN                                                                    \
)                                                                              \
    /**                                                                        \
     * @brief Compare two equally authoritative scalars symmetrically.         \
     *                                                                          \
     * Neither member of a covariance pair is an analytic "expected" value,   \
     * so contract 64.11 scales the tolerance by both magnitudes.              \
     */                                                                        \
    static int                                                                 \
    invariant_close_##SUFFIX(                                                  \
        const SCALAR left,                                                     \
        const SCALAR right                                                     \
    )                                                                          \
    {                                                                          \
        if (!isfinite(left) || !isfinite(right))                               \
            return 0;                                                          \
                                                                               \
        const SCALAR magnitude =                                               \
            FMAX_FN(FABS_FN(left), FABS_FN(right));                            \
        const SCALAR scale = FMAX_FN(ONE, magnitude);                         \
        const SCALAR tolerance =                                               \
            (SCALAR)4096 * (EPSILON_VALUE) * scale;                            \
                                                                               \
        return FABS_FN(left - right) <= tolerance;                             \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Verify the full propagation-level proper-rotation covariance.    \
     *                                                                          \
     * Both paths use the exact axial fixture already proven independently by  \
     * the analytic-oracle slice. Gravity and constant B8 loads are zero so    \
     * the only translational acceleration is aerodynamic.                     \
     *                                                                          \
     * Eight h=0.125 s steps cover one second, exactly matching the accepted   \
     * contract. Every completed step is checked rather than only the endpoint.\
     */                                                                        \
    static int                                                                 \
    test_rotation_covariance_##SUFFIX(void)                                    \
    {                                                                          \
        frame_context_##SUFFIX##_t reference_frame = {0};                     \
        frame_context_##SUFFIX##_t rotated_frame = {0};                       \
                                                                               \
        environment_context_##SUFFIX##_t reference_environment = {0};        \
        environment_context_##SUFFIX##_t rotated_environment = {0};          \
                                                                               \
        const bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t model =            \
            axial_model_##SUFFIX();                                            \
                                                                               \
        bbtc_eb_aerodynamic_coefficient_provider_##SUFFIX##_t                 \
            coefficient_provider = {0};                                        \
                                                                               \
        if (bbtc_eb_basic_aerodynamic_model_provider_bind_##SUFFIX(           \
                &model,                                                        \
                &coefficient_provider                                          \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            reference_config = {0};                                            \
                                                                               \
        reference_config.projectile = projectile_##SUFFIX();                   \
        reference_config.reference_frame_provider.sample =                    \
            sample_frame_##SUFFIX;                                             \
        reference_config.reference_frame_provider.context =                   \
            &reference_frame;                                                  \
        reference_config.environment_provider.sample =                        \
            sample_environment_##SUFFIX;                                       \
        reference_config.environment_provider.context =                       \
            &reference_environment;                                            \
        reference_config.aerodynamic_coefficient_provider =                   \
            coefficient_provider;                                              \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            rotated_config = reference_config;                                 \
                                                                               \
        rotated_config.reference_frame_provider.context = &rotated_frame;     \
        rotated_config.environment_provider.context = &rotated_environment;   \
                                                                               \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t                        \
            reference_provider = {0};                                          \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t                        \
            rotated_provider = {0};                                            \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &reference_config,                                             \
                &reference_provider                                            \
            ) != BBTC_STATUS_SUCCESS                                          \
            || bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(           \
                &rotated_config,                                               \
                &rotated_provider                                              \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t reference_state = {0};          \
        reference_state.orientation_world_from_body.w = ONE;                  \
        reference_state.velocity_m_per_s.x = FOUR;                            \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t rotated_state = {0};            \
        rotated_state.orientation_world_from_body.z = ONE;                    \
        rotated_state.velocity_m_per_s.x = -FOUR;                             \
                                                                               \
        for (size_t step = 0; step < 8; ++step)                              \
        {                                                                      \
            if (bbtc_eb_rk4_step_##SUFFIX(                                    \
                    &reference_provider,                                       \
                    EIGHTH,                                                    \
                    &reference_state                                           \
                ) != BBTC_STATUS_SUCCESS                                      \
                || bbtc_eb_rk4_step_##SUFFIX(                                \
                    &rotated_provider,                                         \
                    EIGHTH,                                                    \
                    &rotated_state                                             \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const size_t expected_stage_count = 4 * (step + 1);               \
            const SCALAR expected_time =                                       \
                EIGHTH * (SCALAR)(step + 1);                                  \
                                                                               \
            if (reference_frame.sample_count != expected_stage_count          \
                || rotated_frame.sample_count != expected_stage_count          \
                || reference_environment.sample_count                         \
                    != expected_stage_count                                    \
                || rotated_environment.sample_count                           \
                    != expected_stage_count                                    \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(                \
                    &reference_state                                           \
                ) != BBTC_STATUS_SUCCESS                                      \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(                \
                    &rotated_state                                             \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * Translational covariance: the two X trajectories are exact     \
             * proper-rotation images, while no lateral component may appear.  \
             */                                                                \
            if (!invariant_close_##SUFFIX(                                    \
                    reference_state.position_m.x,                              \
                    -rotated_state.position_m.x                                \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    reference_state.velocity_m_per_s.x,                        \
                    -rotated_state.velocity_m_per_s.x                          \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    reference_state.position_m.y,                              \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    reference_state.position_m.z,                              \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    rotated_state.position_m.y,                                \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    rotated_state.position_m.z,                                \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    reference_state.velocity_m_per_s.y,                        \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    reference_state.velocity_m_per_s.z,                        \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    rotated_state.velocity_m_per_s.y,                          \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    rotated_state.velocity_m_per_s.z,                          \
                    ZERO                                                       \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * Neither fixture has aerodynamic or constant moment. Angular    \
             * velocity therefore remains zero, and each exact initial         \
             * orientation must remain fixed.                                  \
             */                                                                \
            if (!invariant_close_##SUFFIX(                                    \
                    reference_state.angular_velocity_body_rad_per_s.x,         \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    reference_state.angular_velocity_body_rad_per_s.y,         \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    reference_state.angular_velocity_body_rad_per_s.z,         \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    rotated_state.angular_velocity_body_rad_per_s.x,           \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    rotated_state.angular_velocity_body_rad_per_s.y,           \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    rotated_state.angular_velocity_body_rad_per_s.z,           \
                    ZERO                                                       \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    reference_state.orientation_world_from_body.x,             \
                    ZERO                                                       \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    reference_state.orientation_world_from_body.y,             \
                    ZERO                                                       \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    reference_state.orientation_world_from_body.z,             \
                    ZERO                                                       \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    reference_state.orientation_world_from_body.w,             \
                    ONE                                                        \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    rotated_state.orientation_world_from_body.x,               \
                    ZERO                                                       \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    rotated_state.orientation_world_from_body.y,               \
                    ZERO                                                       \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    rotated_state.orientation_world_from_body.z,               \
                    ONE                                                        \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    rotated_state.orientation_world_from_body.w,               \
                    ZERO                                                       \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    reference_state.time_s,                                    \
                    expected_time                                              \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    rotated_state.time_s,                                      \
                    expected_time                                              \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Require an unmistakably aerodynamic final state. If either path     \
         * accidentally skipped aerodynamics, |v_x| would remain exactly 4.    \
         */                                                                    \
        if (!(reference_state.position_m.x > ZERO)                            \
            || !(rotated_state.position_m.x < ZERO)                           \
            || !(reference_state.velocity_m_per_s.x > ZERO)                   \
            || !(reference_state.velocity_m_per_s.x < FOUR)                   \
            || !(rotated_state.velocity_m_per_s.x < ZERO)                     \
            || !(rotated_state.velocity_m_per_s.x > -FOUR))                   \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_ROTATION_COVARIANCE_FAMILY(
    float,
    float,
    0.0f,
    1.0f,
    4.0f,
    0.125f,
    FLT_EPSILON,
    fabsf,
    fmaxf
)

BBTC_TEST_DEFINE_ROTATION_COVARIANCE_FAMILY(
    double,
    double,
    0.0,
    1.0,
    4.0,
    0.125,
    DBL_EPSILON,
    fabs,
    fmax
)

BBTC_TEST_DEFINE_ROTATION_COVARIANCE_FAMILY(
    long_double,
    long double,
    0.0L,
    1.0L,
    4.0L,
    0.125L,
    LDBL_EPSILON,
    fabsl,
    fmaxl
)

#undef BBTC_TEST_DEFINE_ROTATION_COVARIANCE_FAMILY



/*****************************************************************************/
/* Axisymmetric nonzero-incidence mirror symmetry                            */
/*****************************************************************************/

/**
 * @brief Define the two EB3.6 mirror-symmetry proofs for one scalar family.
 *
 * These fixtures validate something the axial oracles cannot: whether
 * transverse aerodynamic force and moment retain the symmetries required by
 * the sealed axisymmetric EB3.3 coefficient model after attitude dynamics and
 * repeated integration are allowed to evolve.
 *
 * The frozen model is:
 *
 *     C_X0             = -0.25
 *     delta C_X(back)  = 0
 *     K_force          = +0.5
 *     K_moment         = -0.25
 *
 * EB3.3 evaluates transverse-direction components t_y and t_z as:
 *
 *     C_Y = -K_force * t_y
 *     C_Z = -K_force * t_z
 *
 *     C_m =  K_moment * t_z
 *     C_n = -K_moment * t_y
 *
 * Consequently, changing only the sign of sideslip reverses both lateral
 * force and yaw moment, while changing only the sign of angle of attack
 * reverses both vertical force and pitch moment.
 *
 * The model is axisymmetric, so its X response is even under these mirror
 * operations. The resulting propagated trajectories must therefore preserve
 * the corresponding planar reflection.
 *
 * The validation intentionally checks the complete state after every RK4
 * step. A final-state-only comparison could hide an intermediate violation
 * that happened to cancel numerically later.
 *
 * The quaternion checks deserve special attention. Unit quaternions double
 * cover SO(3): q and -q describe the same physical orientation. For these
 * short 0.25-second fixtures, both trajectories begin at identity and remain
 * close enough to it that q.w must stay strictly positive. That fixes the
 * continuous quaternion representative and makes componentwise mirror
 * statements meaningful rather than ambiguous under q <-> -q.
 */
#define BBTC_TEST_DEFINE_MIRROR_FAMILY(                                        \
    SUFFIX,                                                                    \
    SCALAR,                                                                    \
    ZERO,                                                                      \
    ONE,                                                                       \
    TWO,                                                                       \
    FOUR,                                                                      \
    HUNDRED,                                                                   \
    HALF,                                                                      \
    QUARTER,                                                                   \
    THIRTY_SECOND,                                                             \
    FABS_FN,                                                                   \
    ATAN2_FN                                                                   \
)                                                                              \
    /**                                                                        \
     * @brief Construct the exact EB3.3 model frozen for mirror validation.   \
     *                                                                          \
     * The deliberately wide Mach/incidence calibration envelope prevents     \
     * applicability metadata from becoming the quantity under test. The      \
     * mathematical pi endpoint is constructed natively with atan2 rather than \
     * imported through a double-only constant.                                \
     */                                                                        \
    static bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t                        \
    mirror_model_##SUFFIX(void)                                                \
    {                                                                          \
        bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t model = {0};             \
                                                                               \
        const SCALAR pi =                                                      \
            FABS_FN(ATAN2_FN(ZERO, -ONE));                                     \
                                                                               \
        model.zero_incidence_axial_force_coefficient = -QUARTER;              \
        model.backward_minus_forward_axial_force_coefficient = ZERO;          \
        model.transverse_force_slope_per_rad = HALF;                           \
        model.transverse_moment_slope_per_rad = -QUARTER;                     \
        model.minimum_calibrated_mach = ZERO;                                  \
        model.maximum_calibrated_mach = HUNDRED;                               \
        model.maximum_calibrated_incidence_rad = pi;                           \
                                                                               \
        return model;                                                          \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Validate the +Y/-Y sideslip reflection.                          \
     *                                                                          \
     * Initial states:                                                         \
     *                                                                          \
     *     plus:  v_R = (4, +1, 0)                                             \
     *     minus: v_R = (4, -1, 0)                                             \
     *                                                                          \
     * With identity initial attitude, this is initially pure body-frame       \
     * sideslip. Axisymmetry requires the X response to agree while Y          \
     * translation, yaw rate, and quaternion-z response reverse sign.          \
     */                                                                        \
    static int                                                                 \
    test_sideslip_mirror_##SUFFIX(void)                                        \
    {                                                                          \
        frame_context_##SUFFIX##_t plus_frame = {0};                          \
        frame_context_##SUFFIX##_t minus_frame = {0};                         \
        environment_context_##SUFFIX##_t plus_environment = {0};             \
        environment_context_##SUFFIX##_t minus_environment = {0};            \
                                                                               \
        const bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t model =            \
            mirror_model_##SUFFIX();                                           \
                                                                               \
        bbtc_eb_aerodynamic_coefficient_provider_##SUFFIX##_t                 \
            coefficient_provider = {0};                                        \
                                                                               \
        if (bbtc_eb_basic_aerodynamic_model_provider_bind_##SUFFIX(           \
                &model,                                                        \
                &coefficient_provider                                          \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            plus_config = {0};                                                 \
                                                                               \
        plus_config.projectile = projectile_##SUFFIX();                        \
        plus_config.reference_frame_provider.sample = sample_frame_##SUFFIX;  \
        plus_config.reference_frame_provider.context = &plus_frame;           \
        plus_config.environment_provider.sample =                             \
            sample_environment_##SUFFIX;                                       \
        plus_config.environment_provider.context = &plus_environment;         \
        plus_config.aerodynamic_coefficient_provider = coefficient_provider;  \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            minus_config = plus_config;                                        \
                                                                               \
        minus_config.reference_frame_provider.context = &minus_frame;         \
        minus_config.environment_provider.context = &minus_environment;       \
                                                                               \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t plus_provider = {0};   \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t minus_provider = {0};  \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &plus_config,                                                  \
                &plus_provider                                                 \
            ) != BBTC_STATUS_SUCCESS                                          \
            || bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(           \
                &minus_config,                                                 \
                &minus_provider                                                \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t plus_state = {0};               \
        plus_state.orientation_world_from_body.w = ONE;                       \
        plus_state.velocity_m_per_s.x = FOUR;                                 \
        plus_state.velocity_m_per_s.y = ONE;                                  \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t minus_state = {0};              \
        minus_state.orientation_world_from_body.w = ONE;                      \
        minus_state.velocity_m_per_s.x = FOUR;                                \
        minus_state.velocity_m_per_s.y = -ONE;                                \
                                                                               \
        for (size_t step = 0; step < 8; ++step)                              \
        {                                                                      \
            if (bbtc_eb_rk4_step_##SUFFIX(                                    \
                    &plus_provider,                                            \
                    THIRTY_SECOND,                                             \
                    &plus_state                                                \
                ) != BBTC_STATUS_SUCCESS                                      \
                || bbtc_eb_rk4_step_##SUFFIX(                                \
                    &minus_provider,                                           \
                    THIRTY_SECOND,                                             \
                    &minus_state                                               \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const size_t expected_stage_count = 4 * (step + 1);               \
            const SCALAR expected_time =                                       \
                THIRTY_SECOND * (SCALAR)(step + 1);                           \
                                                                               \
            if (plus_frame.sample_count != expected_stage_count               \
                || minus_frame.sample_count != expected_stage_count            \
                || plus_environment.sample_count != expected_stage_count       \
                || minus_environment.sample_count != expected_stage_count      \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(&plus_state)    \
                    != BBTC_STATUS_SUCCESS                                    \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(&minus_state)   \
                    != BBTC_STATUS_SUCCESS)                                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * X is even under the sideslip reflection. Y is odd. No Z         \
             * translation is permitted in this planar yaw problem.            \
             */                                                                \
            if (!invariant_close_##SUFFIX(                                    \
                    plus_state.position_m.x,                                   \
                    minus_state.position_m.x                                   \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.velocity_m_per_s.x,                             \
                    minus_state.velocity_m_per_s.x                             \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.position_m.y,                                   \
                    -minus_state.position_m.y                                  \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.velocity_m_per_s.y,                             \
                    -minus_state.velocity_m_per_s.y                            \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.position_m.z,                                   \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.position_m.z,                                  \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.velocity_m_per_s.z,                             \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.velocity_m_per_s.z,                            \
                    ZERO                                                       \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * The yaw moment is odd in sideslip. Roll and pitch remain zero.  \
             */                                                                \
            if (!invariant_close_##SUFFIX(                                    \
                    plus_state.angular_velocity_body_rad_per_s.x,              \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.angular_velocity_body_rad_per_s.x,             \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.angular_velocity_body_rad_per_s.y,              \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.angular_velocity_body_rad_per_s.y,             \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.angular_velocity_body_rad_per_s.z,              \
                    -minus_state.angular_velocity_body_rad_per_s.z             \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * Pure yaw evolution lives only in quaternion z/w. Positive w    \
             * selects the common continuous quaternion representative.         \
             */                                                                \
            if (!invariant_close_##SUFFIX(                                    \
                    plus_state.orientation_world_from_body.x,                  \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.orientation_world_from_body.x,                 \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.orientation_world_from_body.y,                  \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.orientation_world_from_body.y,                 \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.orientation_world_from_body.z,                  \
                    -minus_state.orientation_world_from_body.z                 \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.orientation_world_from_body.w,                  \
                    minus_state.orientation_world_from_body.w                  \
                )                                                              \
                || !(plus_state.orientation_world_from_body.w > ZERO)         \
                || !(minus_state.orientation_world_from_body.w > ZERO)        \
                || !expected_close_##SUFFIX(                                  \
                    plus_state.time_s,                                         \
                    expected_time                                              \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    minus_state.time_s,                                        \
                    expected_time                                              \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Require genuine transverse force and moment response. The mirror    \
         * equations alone would also hold for a broken implementation that    \
         * silently returned zero transverse aerodynamics.                     \
         */                                                                    \
        if (invariant_close_##SUFFIX(                                         \
                plus_state.velocity_m_per_s.y,                                 \
                ONE                                                            \
            )                                                                  \
            || invariant_close_##SUFFIX(                                      \
                minus_state.velocity_m_per_s.y,                                \
                -ONE                                                           \
            )                                                                  \
            || invariant_close_##SUFFIX(                                      \
                plus_state.angular_velocity_body_rad_per_s.z,                  \
                ZERO                                                           \
            )                                                                  \
            || invariant_close_##SUFFIX(                                      \
                plus_state.orientation_world_from_body.z,                      \
                ZERO                                                           \
            ))                                                                 \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Validate the +Z/-Z angle-of-attack reflection.                   \
     *                                                                          \
     * Initial states:                                                         \
     *                                                                          \
     *     plus:  v_R = (4, 0, +1)                                             \
     *     minus: v_R = (4, 0, -1)                                             \
     *                                                                          \
     * This is the pitch-plane counterpart of the sideslip proof. X remains   \
     * even; Z translation, pitch rate, and quaternion-y are odd.              \
     */                                                                        \
    static int                                                                 \
    test_angle_of_attack_mirror_##SUFFIX(void)                                 \
    {                                                                          \
        frame_context_##SUFFIX##_t plus_frame = {0};                          \
        frame_context_##SUFFIX##_t minus_frame = {0};                         \
        environment_context_##SUFFIX##_t plus_environment = {0};             \
        environment_context_##SUFFIX##_t minus_environment = {0};            \
                                                                               \
        const bbtc_eb_basic_aerodynamic_model_##SUFFIX##_t model =            \
            mirror_model_##SUFFIX();                                           \
                                                                               \
        bbtc_eb_aerodynamic_coefficient_provider_##SUFFIX##_t                 \
            coefficient_provider = {0};                                        \
                                                                               \
        if (bbtc_eb_basic_aerodynamic_model_provider_bind_##SUFFIX(           \
                &model,                                                        \
                &coefficient_provider                                          \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            plus_config = {0};                                                 \
                                                                               \
        plus_config.projectile = projectile_##SUFFIX();                        \
        plus_config.reference_frame_provider.sample = sample_frame_##SUFFIX;  \
        plus_config.reference_frame_provider.context = &plus_frame;           \
        plus_config.environment_provider.sample =                             \
            sample_environment_##SUFFIX;                                       \
        plus_config.environment_provider.context = &plus_environment;         \
        plus_config.aerodynamic_coefficient_provider = coefficient_provider;  \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            minus_config = plus_config;                                        \
                                                                               \
        minus_config.reference_frame_provider.context = &minus_frame;         \
        minus_config.environment_provider.context = &minus_environment;       \
                                                                               \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t plus_provider = {0};   \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t minus_provider = {0};  \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &plus_config,                                                  \
                &plus_provider                                                 \
            ) != BBTC_STATUS_SUCCESS                                          \
            || bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(           \
                &minus_config,                                                 \
                &minus_provider                                                \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t plus_state = {0};               \
        plus_state.orientation_world_from_body.w = ONE;                       \
        plus_state.velocity_m_per_s.x = FOUR;                                 \
        plus_state.velocity_m_per_s.z = ONE;                                  \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t minus_state = {0};              \
        minus_state.orientation_world_from_body.w = ONE;                      \
        minus_state.velocity_m_per_s.x = FOUR;                                \
        minus_state.velocity_m_per_s.z = -ONE;                                \
                                                                               \
        for (size_t step = 0; step < 8; ++step)                              \
        {                                                                      \
            if (bbtc_eb_rk4_step_##SUFFIX(                                    \
                    &plus_provider,                                            \
                    THIRTY_SECOND,                                             \
                    &plus_state                                                \
                ) != BBTC_STATUS_SUCCESS                                      \
                || bbtc_eb_rk4_step_##SUFFIX(                                \
                    &minus_provider,                                           \
                    THIRTY_SECOND,                                             \
                    &minus_state                                               \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const size_t expected_stage_count = 4 * (step + 1);               \
            const SCALAR expected_time =                                       \
                THIRTY_SECOND * (SCALAR)(step + 1);                           \
                                                                               \
            if (plus_frame.sample_count != expected_stage_count               \
                || minus_frame.sample_count != expected_stage_count            \
                || plus_environment.sample_count != expected_stage_count       \
                || minus_environment.sample_count != expected_stage_count      \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(&plus_state)    \
                    != BBTC_STATUS_SUCCESS                                    \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(&minus_state)   \
                    != BBTC_STATUS_SUCCESS)                                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * X is even under the pitch-plane reflection. Z is odd. Y must   \
             * remain exactly on the invariant plane within native tolerance.  \
             */                                                                \
            if (!invariant_close_##SUFFIX(                                    \
                    plus_state.position_m.x,                                   \
                    minus_state.position_m.x                                   \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.velocity_m_per_s.x,                             \
                    minus_state.velocity_m_per_s.x                             \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.position_m.z,                                   \
                    -minus_state.position_m.z                                  \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.velocity_m_per_s.z,                             \
                    -minus_state.velocity_m_per_s.z                            \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.position_m.y,                                   \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.position_m.y,                                  \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.velocity_m_per_s.y,                             \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.velocity_m_per_s.y,                            \
                    ZERO                                                       \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * The pitch moment is odd in angle of attack. Roll and yaw stay  \
             * zero for this planar fixture.                                    \
             */                                                                \
            if (!invariant_close_##SUFFIX(                                    \
                    plus_state.angular_velocity_body_rad_per_s.x,              \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.angular_velocity_body_rad_per_s.x,             \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.angular_velocity_body_rad_per_s.z,              \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.angular_velocity_body_rad_per_s.z,             \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.angular_velocity_body_rad_per_s.y,              \
                    -minus_state.angular_velocity_body_rad_per_s.y             \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            /*                                                                 \
             * Pure pitch evolution lives only in quaternion y/w. As in the   \
             * yaw pair, q.w must remain positive in both trajectories.         \
             */                                                                \
            if (!invariant_close_##SUFFIX(                                    \
                    plus_state.orientation_world_from_body.x,                  \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.orientation_world_from_body.x,                 \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.orientation_world_from_body.z,                  \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    minus_state.orientation_world_from_body.z,                 \
                    ZERO                                                       \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.orientation_world_from_body.y,                  \
                    -minus_state.orientation_world_from_body.y                 \
                )                                                              \
                || !invariant_close_##SUFFIX(                                 \
                    plus_state.orientation_world_from_body.w,                  \
                    minus_state.orientation_world_from_body.w                  \
                )                                                              \
                || !(plus_state.orientation_world_from_body.w > ZERO)         \
                || !(minus_state.orientation_world_from_body.w > ZERO)        \
                || !expected_close_##SUFFIX(                                  \
                    plus_state.time_s,                                         \
                    expected_time                                              \
                )                                                              \
                || !expected_close_##SUFFIX(                                  \
                    minus_state.time_s,                                        \
                    expected_time                                              \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Again require real transverse force and moment, rather than merely  \
         * a mathematically symmetric pair of zero responses.                  \
         */                                                                    \
        if (invariant_close_##SUFFIX(                                         \
                plus_state.velocity_m_per_s.z,                                 \
                ONE                                                            \
            )                                                                  \
            || invariant_close_##SUFFIX(                                      \
                minus_state.velocity_m_per_s.z,                                \
                -ONE                                                           \
            )                                                                  \
            || invariant_close_##SUFFIX(                                      \
                plus_state.angular_velocity_body_rad_per_s.y,                  \
                ZERO                                                           \
            )                                                                  \
            || invariant_close_##SUFFIX(                                      \
                plus_state.orientation_world_from_body.y,                      \
                ZERO                                                           \
            ))                                                                 \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_MIRROR_FAMILY(
    float,
    float,
    0.0f,
    1.0f,
    2.0f,
    4.0f,
    100.0f,
    0.5f,
    0.25f,
    0.03125f,
    fabsf,
    atan2f
)

BBTC_TEST_DEFINE_MIRROR_FAMILY(
    double,
    double,
    0.0,
    1.0,
    2.0,
    4.0,
    100.0,
    0.5,
    0.25,
    0.03125,
    fabs,
    atan2
)

BBTC_TEST_DEFINE_MIRROR_FAMILY(
    long_double,
    long double,
    0.0L,
    1.0L,
    2.0L,
    4.0L,
    100.0L,
    0.5L,
    0.25L,
    0.03125L,
    fabsl,
    atan2l
)

#undef BBTC_TEST_DEFINE_MIRROR_FAMILY



/*****************************************************************************/
/* Generic-provider RK4 stage counts and deterministic repeated propagation  */
/*****************************************************************************/

/**
 * @brief Define the final EB3.6 stage/determinism proof for one scalar family.
 *
 * The earlier analytic and symmetry fixtures exercise the complete physical
 * pipeline, but their EB3.3 basic-model adapter intentionally hides its
 * internal callback count.
 *
 * This final fixture therefore supplies a directly observable generic
 * aerodynamic-coefficient provider.
 *
 * The provider returns one constant, nonzero axial coefficient:
 *
 *     C_X = -0.25
 *
 * and exact zero for every other force/moment coefficient.
 *
 * Its physical output does NOT depend on its invocation counter. The counter
 * exists only as observational test state:
 *
 *     ++invocation_count;
 *     return the same complete coefficient result;
 *
 * This distinction matters. A callback that changed its physics according to
 * call number could make RK4 stage ordering part of the physical model and
 * would defeat the determinism guarantee this fixture is intended to test.
 *
 * For every successful fixed-step classical RK4 step, B11 evaluates its B10
 * derivative provider exactly four times. The sealed EB3.5 ordering reaches:
 *
 *     B7 -> B5 -> relative air -> EB3.1 -> EB3.2 -> coefficient provider
 *
 * once during each such derivative evaluation for an ordinary non-structural
 * aerodynamic state.
 *
 * Therefore, after N completed steps:
 *
 *     B7 samples                 = 4 * N
 *     B5 samples                 = 4 * N
 *     coefficient evaluations   = 4 * N
 *
 * Two completely separate runs begin from identical explicit physical inputs
 * and freshly zeroed observational contexts. Exact field-wise equality after
 * every completed step proves that callback history does not leak into the
 * physical state.
 */
#define BBTC_TEST_DEFINE_GENERIC_STAGE_FAMILY(                                 \
    SUFFIX,                                                                    \
    SCALAR,                                                                    \
    ZERO,                                                                      \
    ONE,                                                                       \
    FOUR,                                                                      \
    QUARTER,                                                                   \
    EIGHTH                                                                     \
)                                                                              \
    typedef struct generic_coefficient_context_##SUFFIX##_t                    \
    {                                                                          \
        size_t invocation_count;                                               \
    }                                                                          \
    generic_coefficient_context_##SUFFIX##_t;                                  \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Observable, physically history-independent generic provider.     \
     *                                                                          \
     * The callback validates that EB3.5 is actually presenting the expected  \
     * non-structural axial request. Its complete result is initialized on     \
     * every successful invocation before C_X is assigned.                      \
     *                                                                          \
     * Importantly, `invocation_count` is never consulted while choosing the   \
     * aerodynamic coefficients. It can observe execution, but it cannot feed  \
     * back into the trajectory.                                                \
     */                                                                        \
    static bbtc_status_e                                                       \
    generic_stage_coefficient_##SUFFIX(                                        \
        const void* const context,                                             \
        const SCALAR mach_number,                                              \
        const bbtc_eb_aerodynamic_angles_##SUFFIX##_t* const angles,          \
        bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t* const out_result \
    )                                                                          \
    {                                                                          \
        if (context == NULL || angles == NULL || out_result == NULL)           \
            return BBTC_STATUS_INVALID_ARGUMENT;                               \
                                                                               \
        if (!(mach_number > ZERO)                                              \
            || !isfinite(mach_number)                                          \
            || angles->angle_of_attack_rad != ZERO                            \
            || angles->sideslip_angle_rad != ZERO)                            \
        {                                                                      \
            return BBTC_STATUS_OUTSIDE_DOMAIN;                                 \
        }                                                                      \
                                                                               \
        generic_coefficient_context_##SUFFIX##_t* const observation =         \
            (generic_coefficient_context_##SUFFIX##_t*)context;               \
                                                                               \
        ++observation->invocation_count;                                       \
                                                                               \
        /*                                                                     \
         * Whole-record initialization is deliberate. The EB3.5 callback       \
         * contract requires a successful callback to initialize the complete  \
         * result rather than relying on the dispatcher's zero-entry state.     \
         */                                                                    \
        *out_result =                                                          \
            (bbtc_eb_aerodynamic_coefficient_result_##SUFFIX##_t){0};         \
                                                                               \
        out_result->coefficients.force_x_coefficient = -QUARTER;              \
        out_result->applicability_flags =                                      \
            BBTC_APPLICABILITY_NONE_REPORTED;                                  \
                                                                               \
        return BBTC_STATUS_SUCCESS;                                            \
    }                                                                          \
                                                                               \
                                                                               \
    /**                                                                        \
     * @brief Prove exact four-stage sampling and deterministic propagation.   \
     *                                                                          \
     * Each run owns separate B7, B5, and coefficient observation contexts.    \
     * Binding is checked explicitly before integration; all three counters    \
     * must still be zero afterward, proving configuration/binding does not     \
     * sample physical providers.                                               \
     *                                                                          \
     * During propagation, exact 4*N counts are verified after every completed \
     * step rather than only at the endpoint.                                   \
     */                                                                        \
    static int                                                                 \
    test_generic_stage_determinism_##SUFFIX(void)                              \
    {                                                                          \
        frame_context_##SUFFIX##_t first_frame = {0};                         \
        frame_context_##SUFFIX##_t second_frame = {0};                        \
                                                                               \
        environment_context_##SUFFIX##_t first_environment = {0};            \
        environment_context_##SUFFIX##_t second_environment = {0};           \
                                                                               \
        generic_coefficient_context_##SUFFIX##_t first_coefficients = {0};    \
        generic_coefficient_context_##SUFFIX##_t second_coefficients = {0};   \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            first_config = {0};                                                \
                                                                               \
        first_config.projectile = projectile_##SUFFIX();                       \
        first_config.reference_frame_provider.sample = sample_frame_##SUFFIX; \
        first_config.reference_frame_provider.context = &first_frame;         \
        first_config.environment_provider.sample =                            \
            sample_environment_##SUFFIX;                                       \
        first_config.environment_provider.context = &first_environment;       \
        first_config.aerodynamic_coefficient_provider.evaluate =              \
            generic_stage_coefficient_##SUFFIX;                               \
        first_config.aerodynamic_coefficient_provider.context =               \
            &first_coefficients;                                               \
                                                                               \
        bbtc_eb_inertial_aerodynamic_provider_config_##SUFFIX##_t             \
            second_config = first_config;                                      \
                                                                               \
        second_config.reference_frame_provider.context = &second_frame;       \
        second_config.environment_provider.context = &second_environment;     \
        second_config.aerodynamic_coefficient_provider.context =              \
            &second_coefficients;                                              \
                                                                               \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t first_provider = {0};  \
        bbtc_eb_state_derivative_provider_##SUFFIX##_t second_provider = {0}; \
                                                                               \
        if (bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(              \
                &first_config,                                                 \
                &first_provider                                                \
            ) != BBTC_STATUS_SUCCESS                                          \
            || bbtc_eb_inertial_aerodynamic_provider_bind_##SUFFIX(           \
                &second_config,                                                \
                &second_provider                                               \
            ) != BBTC_STATUS_SUCCESS)                                         \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * EB3.5 configuration validation is structural and must not sample    \
         * B7, B5, or the coefficient provider during binding.                 \
         */                                                                    \
        if (first_frame.sample_count != 0                                     \
            || second_frame.sample_count != 0                                 \
            || first_environment.sample_count != 0                            \
            || second_environment.sample_count != 0                           \
            || first_coefficients.invocation_count != 0                       \
            || second_coefficients.invocation_count != 0)                     \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t first_state = {0};              \
        first_state.orientation_world_from_body.w = ONE;                      \
        first_state.velocity_m_per_s.x = FOUR;                                \
                                                                               \
        bbtc_eb_rigid_body_state_##SUFFIX##_t second_state = first_state;     \
                                                                               \
        for (size_t step = 0; step < 8; ++step)                              \
        {                                                                      \
            if (bbtc_eb_rk4_step_##SUFFIX(                                    \
                    &first_provider,                                           \
                    EIGHTH,                                                    \
                    &first_state                                               \
                ) != BBTC_STATUS_SUCCESS                                      \
                || bbtc_eb_rk4_step_##SUFFIX(                                \
                    &second_provider,                                          \
                    EIGHTH,                                                    \
                    &second_state                                              \
                ) != BBTC_STATUS_SUCCESS)                                     \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            const size_t expected_stage_count = 4 * (step + 1);               \
                                                                               \
            if (first_frame.sample_count != expected_stage_count              \
                || second_frame.sample_count != expected_stage_count           \
                || first_environment.sample_count != expected_stage_count      \
                || second_environment.sample_count != expected_stage_count     \
                || first_coefficients.invocation_count                        \
                    != expected_stage_count                                    \
                || second_coefficients.invocation_count                       \
                    != expected_stage_count)                                   \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
                                                                               \
            if (bbtc_eb_rigid_body_state_validate_##SUFFIX(&first_state)      \
                    != BBTC_STATUS_SUCCESS                                    \
                || bbtc_eb_rigid_body_state_validate_##SUFFIX(&second_state)  \
                    != BBTC_STATUS_SUCCESS                                    \
                || !structural_state_equal_##SUFFIX(                          \
                    &first_state,                                              \
                    &second_state                                              \
                ))                                                             \
            {                                                                  \
                return EXIT_FAILURE;                                           \
            }                                                                  \
        }                                                                      \
                                                                               \
        /*                                                                     \
         * Require the generic coefficient to have produced genuine drag.      \
         * Otherwise exact deterministic equality would be scientifically      \
         * weaker: two inertial constant-velocity trajectories would also      \
         * compare exactly.                                                     \
         */                                                                    \
        if (!(first_state.position_m.x > ZERO)                                \
            || !(first_state.velocity_m_per_s.x > ZERO)                       \
            || !(first_state.velocity_m_per_s.x < FOUR)                       \
            || first_coefficients.invocation_count != 32                      \
            || second_coefficients.invocation_count != 32)                    \
        {                                                                      \
            return EXIT_FAILURE;                                               \
        }                                                                      \
                                                                               \
        return EXIT_SUCCESS;                                                   \
    }


BBTC_TEST_DEFINE_GENERIC_STAGE_FAMILY(
    float,
    float,
    0.0f,
    1.0f,
    4.0f,
    0.25f,
    0.125f
)

BBTC_TEST_DEFINE_GENERIC_STAGE_FAMILY(
    double,
    double,
    0.0,
    1.0,
    4.0,
    0.25,
    0.125
)

BBTC_TEST_DEFINE_GENERIC_STAGE_FAMILY(
    long_double,
    long double,
    0.0L,
    1.0L,
    4.0L,
    0.25L,
    0.125L
)

#undef BBTC_TEST_DEFINE_GENERIC_STAGE_FAMILY


/**
 * @brief Execute the complete EB3.6 propagation/invariant validation matrix.
 *
 * This one executable now contains every validation family frozen by the
 * accepted EB3.6 contract:
 *
 * - independent stationary-air quadratic-drag propagation;
 * - independent uniformly moving-air quadratic-drag propagation;
 * - three-level RK4 convergence in all native scalar families;
 * - structural-zero equivalence against the sealed vacuum provider;
 * - proper-rotation covariance;
 * - nonzero sideslip mirror symmetry;
 * - nonzero angle-of-attack mirror symmetry;
 * - exact B7/B5/generic-coefficient RK4-stage counts; and
 * - exact deterministic repeated propagation with history-independent
 *   observational callbacks.
 *
 * No production source or public API is introduced by EB3.6.
 */
int
main(void)
{
    if (test_analytic_oracles_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_analytic_oracles_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_analytic_oracles_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_structural_zero_equivalence_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_structural_zero_equivalence_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_structural_zero_equivalence_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_rotation_covariance_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_rotation_covariance_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_rotation_covariance_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_sideslip_mirror_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_sideslip_mirror_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_sideslip_mirror_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_angle_of_attack_mirror_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_angle_of_attack_mirror_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_angle_of_attack_mirror_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_generic_stage_determinism_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_generic_stage_determinism_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_generic_stage_determinism_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}

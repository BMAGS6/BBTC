/**
 * @file
 * @brief EB2.4 end-to-end analytic constant-drag propagation validation.
 *
 * EB2.4 is deliberately validation-only. Expected values are calculated from
 * independent closed-form quadratic-drag solutions and never from BBTC's
 * derivative, aerodynamic, provider-composition, or integration functions.
 *
 * The complete production pipeline exercised here is:
 *
 *   B11 fixed-step RK4
 *       -> B10 state-derivative dispatch
 *           -> EB2.3 inertial constant-drag provider composition
 *               -> B7 reference-frame sampling
 *               -> B5 environment sampling
 *               -> EB2.1 relative-air evaluation
 *               -> EB2.2 constant-drag force evaluation
 *               -> EB1.1 inertial rigid-body equations
 *
 * Three analytic oracles are exercised in float, double, and long double:
 *
 * 1. one-dimensional quadratic drag through stationary air;
 * 2. one-dimensional quadratic drag through uniform moving air; and
 * 3. non-axis-aligned mixed-sign three-dimensional quadratic drag.
 *
 * Each oracle performs three fresh one-second propagations with h = 0.5,
 * 0.25, and 0.125 seconds. The measured translational errors must decrease
 * monotonically and by at least the ratios frozen in contract section 52.5.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


typedef enum drag_oracle_e
{
    DRAG_ORACLE_STATIONARY_1D = 0,
    DRAG_ORACLE_MOVING_AIR_1D = 1,
    DRAG_ORACLE_VECTOR_3D = 2
}
drag_oracle_e;


typedef struct frame_context_float_t
{
    size_t sample_count;
}
frame_context_float_t;


typedef struct environment_context_float_t
{
    size_t sample_count;
    bbtc_eb_vec3_float_t air_velocity_world_m_per_s;
}
environment_context_float_t;


static bbtc_status_e
sample_frame_float(
    const void* context,
    const bbtc_eb_vec3_float_t* position_reference_m,
    float time_s,
    bbtc_eb_reference_frame_sample_float_t* out_sample
)
{
    (void)position_reference_m;
    (void)time_s;

    if (context == NULL || out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    frame_context_float_t* const frame =
        (frame_context_float_t*)context;

    ++frame->sample_count;
    *out_sample = (bbtc_eb_reference_frame_sample_float_t){0};

    return BBTC_STATUS_SUCCESS;
}


static bbtc_status_e
sample_environment_float(
    const void* context,
    const bbtc_eb_vec3_float_t* position_world_m,
    float time_s,
    bbtc_eb_environment_sample_float_t* out_sample
)
{
    (void)position_world_m;
    (void)time_s;

    if (context == NULL || out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    environment_context_float_t* const environment =
        (environment_context_float_t*)context;

    ++environment->sample_count;

    *out_sample = (bbtc_eb_environment_sample_float_t){0};
    out_sample->air_velocity_world_m_per_s =
        environment->air_velocity_world_m_per_s;
    out_sample->temperature_k = 1.0f;
    out_sample->absolute_pressure_pa = 0.0f;
    out_sample->air_density_kg_per_m3 = 2.0f;
    out_sample->speed_of_sound_m_per_s = 10.0f;

    return BBTC_STATUS_SUCCESS;
}


static bbtc_eb_projectile_properties_float_t
projectile_float(void)
{
    bbtc_eb_projectile_properties_float_t projectile = {0};

    projectile.principal_inertia.moment_about_x_kg_m2 = 2.0f;
    projectile.principal_inertia.moment_about_y_kg_m2 = 2.0f;
    projectile.principal_inertia.moment_about_z_kg_m2 = 2.0f;
    projectile.mass_kg = 2.0f;
    projectile.reference_diameter_m = 1.0f;
    projectile.reference_area_m2 = 2.0f;

    return projectile;
}


static bbtc_eb_inertial_constant_drag_provider_config_float_t
config_float(
    frame_context_float_t* frame,
    environment_context_float_t* environment
)
{
    bbtc_eb_inertial_constant_drag_provider_config_float_t config = {0};

    config.projectile = projectile_float();
    config.reference_frame_provider.sample = sample_frame_float;
    config.reference_frame_provider.context = frame;
    config.environment_provider.sample = sample_environment_float;
    config.environment_provider.context = environment;
    config.drag_model.drag_coefficient = 0.5f;

    return config;
}


static bbtc_status_e
propagate_float(
    const bbtc_eb_state_derivative_provider_float_t* provider,
    float step_s,
    size_t step_count,
    bbtc_eb_rigid_body_state_float_t* state
)
{
    for (size_t step = 0; step < step_count; ++step)
    {
        const bbtc_status_e status =
            bbtc_eb_rk4_step_float(provider, step_s, state);

        if (status != BBTC_STATUS_SUCCESS)
            return status;
    }

    return BBTC_STATUS_SUCCESS;
}


static int
close_float(float actual, float expected)
{
    if (!isfinite(actual) || !isfinite(expected))
        return 0;

    const float scale =
        fmaxf(1.0f, fabsf(expected));
    const float tolerance =
        4096.0f * FLT_EPSILON * scale;

    return fabsf(actual - expected) <= tolerance;
}


static int
rotational_invariants_float(const bbtc_eb_rigid_body_state_float_t* state)
{
    return close_float(state->orientation_world_from_body.x, 0.0f)
            && close_float(state->orientation_world_from_body.y, 0.0f)
            && close_float(state->orientation_world_from_body.z, 0.0f)
            && close_float(state->orientation_world_from_body.w, 1.0f)
            && close_float(
                state->angular_velocity_body_rad_per_s.x,
                0.0f
            )
            && close_float(
                state->angular_velocity_body_rad_per_s.y,
                0.0f
            )
            && close_float(
                state->angular_velocity_body_rad_per_s.z,
                0.0f
            )
            && close_float(state->time_s, 1.0f);
}


static int
run_oracle_float(
    drag_oracle_e oracle,
    float step_s,
    size_t step_count,
    float* out_error
)
{
    if (out_error == NULL)
        return EXIT_FAILURE;

    frame_context_float_t frame = {0};
    environment_context_float_t environment = {0};
    bbtc_eb_rigid_body_state_float_t state = {0};

    state.orientation_world_from_body.w = 1.0f;

    switch (oracle)
    {
        case DRAG_ORACLE_STATIONARY_1D:
            state.velocity_m_per_s.x = 4.0f;
            break;

        case DRAG_ORACLE_MOVING_AIR_1D:
            state.velocity_m_per_s.x = 5.0f;
            environment.air_velocity_world_m_per_s.x = 1.0f;
            break;

        case DRAG_ORACLE_VECTOR_3D:
            state.position_m.x = 1.0f;
            state.position_m.y = -2.0f;
            state.position_m.z = 3.0f;
            state.velocity_m_per_s.x = 3.0f;
            state.velocity_m_per_s.y = -4.0f;
            break;

        default:
            return EXIT_FAILURE;
    }

    const bbtc_eb_inertial_constant_drag_provider_config_float_t config =
        config_float(&frame, &environment);
    bbtc_eb_state_derivative_provider_float_t provider = {0};

    if (bbtc_eb_inertial_constant_drag_provider_bind_float(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || propagate_float(&provider, step_s, step_count, &state)
            != BBTC_STATUS_SUCCESS
        || frame.sample_count != 4 * step_count
        || environment.sample_count != 4 * step_count
        || bbtc_eb_rigid_body_state_validate_float(&state) != BBTC_STATUS_SUCCESS
        || !rotational_invariants_float(&state))
    {
        return EXIT_FAILURE;
    }

    float error = 0.0f;

    switch (oracle)
    {
        case DRAG_ORACLE_STATIONARY_1D:
        {
            const float exact_x =
                2.0f * logf(3.0f);
            const float exact_vx =
                4.0f / 3.0f;

            if (!close_float(state.position_m.y, 0.0f)
                || !close_float(state.position_m.z, 0.0f)
                || !close_float(state.velocity_m_per_s.y, 0.0f)
                || !close_float(state.velocity_m_per_s.z, 0.0f))
            {
                return EXIT_FAILURE;
            }

            error = fmaxf(
                fabsf(state.position_m.x - exact_x),
                fabsf(state.velocity_m_per_s.x - exact_vx)
            );
            break;
        }

        case DRAG_ORACLE_MOVING_AIR_1D:
        {
            const float exact_x =
                1.0f + 2.0f * logf(3.0f);
            const float exact_vx =
                7.0f / 3.0f;

            if (!close_float(state.position_m.y, 0.0f)
                || !close_float(state.position_m.z, 0.0f)
                || !close_float(state.velocity_m_per_s.y, 0.0f)
                || !close_float(state.velocity_m_per_s.z, 0.0f))
            {
                return EXIT_FAILURE;
            }

            error = fmaxf(
                fabsf(state.position_m.x - exact_x),
                fabsf(state.velocity_m_per_s.x - exact_vx)
            );
            break;
        }

        case DRAG_ORACLE_VECTOR_3D:
        {
            const float logarithm = logf(3.5f);
            const float exact_rx =
                1.0f
                + (6.0f / 5.0f) * logarithm;
            const float exact_ry =
                -2.0f
                - (8.0f / 5.0f) * logarithm;
            const float exact_rz = 3.0f;
            const float exact_vx =
                6.0f / 7.0f;
            const float exact_vy =
                -8.0f / 7.0f;
            const float exact_vz = 0.0f;

            if (!close_float(state.position_m.z, exact_rz)
                || !close_float(state.velocity_m_per_s.z, exact_vz))
            {
                return EXIT_FAILURE;
            }

            error = fmaxf(
                fmaxf(
                    fmaxf(
                        fabsf(state.position_m.x - exact_rx),
                        fabsf(state.position_m.y - exact_ry)
                    ),
                    fabsf(state.position_m.z - exact_rz)
                ),
                fmaxf(
                    fmaxf(
                        fabsf(state.velocity_m_per_s.x - exact_vx),
                        fabsf(state.velocity_m_per_s.y - exact_vy)
                    ),
                    fabsf(state.velocity_m_per_s.z - exact_vz)
                )
            );
            break;
        }

        default:
            return EXIT_FAILURE;
    }

    *out_error = error;

    return isfinite(error) && error > 0.0f
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
verify_convergence_float(drag_oracle_e oracle)
{
    float error_h0 = 0.0f;
    float error_h1 = 0.0f;
    float error_h2 = 0.0f;

    if (run_oracle_float(
            oracle,
            0.5f,
            2,
            &error_h0
        ) != EXIT_SUCCESS
        || run_oracle_float(
            oracle,
            0.25f,
            4,
            &error_h1
        ) != EXIT_SUCCESS
        || run_oracle_float(
            oracle,
            0.125f,
            8,
            &error_h2
        ) != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return error_h0 > error_h1
            && error_h1 > error_h2
            && error_h0 / error_h1 >= 10.0f
            && error_h1 / error_h2 >= 10.0f
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_all_oracles_float(void)
{
    return verify_convergence_float(DRAG_ORACLE_STATIONARY_1D) == EXIT_SUCCESS
            && verify_convergence_float(DRAG_ORACLE_MOVING_AIR_1D) == EXIT_SUCCESS
            && verify_convergence_float(DRAG_ORACLE_VECTOR_3D) == EXIT_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


typedef struct frame_context_double_t
{
    size_t sample_count;
}
frame_context_double_t;


typedef struct environment_context_double_t
{
    size_t sample_count;
    bbtc_eb_vec3_double_t air_velocity_world_m_per_s;
}
environment_context_double_t;


static bbtc_status_e
sample_frame_double(
    const void* context,
    const bbtc_eb_vec3_double_t* position_reference_m,
    double time_s,
    bbtc_eb_reference_frame_sample_double_t* out_sample
)
{
    (void)position_reference_m;
    (void)time_s;

    if (context == NULL || out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    frame_context_double_t* const frame =
        (frame_context_double_t*)context;

    ++frame->sample_count;
    *out_sample = (bbtc_eb_reference_frame_sample_double_t){0};

    return BBTC_STATUS_SUCCESS;
}


static bbtc_status_e
sample_environment_double(
    const void* context,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_environment_sample_double_t* out_sample
)
{
    (void)position_world_m;
    (void)time_s;

    if (context == NULL || out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    environment_context_double_t* const environment =
        (environment_context_double_t*)context;

    ++environment->sample_count;

    *out_sample = (bbtc_eb_environment_sample_double_t){0};
    out_sample->air_velocity_world_m_per_s =
        environment->air_velocity_world_m_per_s;
    out_sample->temperature_k = 1.0;
    out_sample->absolute_pressure_pa = 0.0;
    out_sample->air_density_kg_per_m3 = 2.0;
    out_sample->speed_of_sound_m_per_s = 10.0;

    return BBTC_STATUS_SUCCESS;
}


static bbtc_eb_projectile_properties_double_t
projectile_double(void)
{
    bbtc_eb_projectile_properties_double_t projectile = {0};

    projectile.principal_inertia.moment_about_x_kg_m2 = 2.0;
    projectile.principal_inertia.moment_about_y_kg_m2 = 2.0;
    projectile.principal_inertia.moment_about_z_kg_m2 = 2.0;
    projectile.mass_kg = 2.0;
    projectile.reference_diameter_m = 1.0;
    projectile.reference_area_m2 = 2.0;

    return projectile;
}


static bbtc_eb_inertial_constant_drag_provider_config_double_t
config_double(
    frame_context_double_t* frame,
    environment_context_double_t* environment
)
{
    bbtc_eb_inertial_constant_drag_provider_config_double_t config = {0};

    config.projectile = projectile_double();
    config.reference_frame_provider.sample = sample_frame_double;
    config.reference_frame_provider.context = frame;
    config.environment_provider.sample = sample_environment_double;
    config.environment_provider.context = environment;
    config.drag_model.drag_coefficient = 0.5;

    return config;
}


static bbtc_status_e
propagate_double(
    const bbtc_eb_state_derivative_provider_double_t* provider,
    double step_s,
    size_t step_count,
    bbtc_eb_rigid_body_state_double_t* state
)
{
    for (size_t step = 0; step < step_count; ++step)
    {
        const bbtc_status_e status =
            bbtc_eb_rk4_step_double(provider, step_s, state);

        if (status != BBTC_STATUS_SUCCESS)
            return status;
    }

    return BBTC_STATUS_SUCCESS;
}


static int
close_double(double actual, double expected)
{
    if (!isfinite(actual) || !isfinite(expected))
        return 0;

    const double scale =
        fmax(1.0, fabs(expected));
    const double tolerance =
        4096.0 * DBL_EPSILON * scale;

    return fabs(actual - expected) <= tolerance;
}


static int
rotational_invariants_double(const bbtc_eb_rigid_body_state_double_t* state)
{
    return close_double(state->orientation_world_from_body.x, 0.0)
            && close_double(state->orientation_world_from_body.y, 0.0)
            && close_double(state->orientation_world_from_body.z, 0.0)
            && close_double(state->orientation_world_from_body.w, 1.0)
            && close_double(
                state->angular_velocity_body_rad_per_s.x,
                0.0
            )
            && close_double(
                state->angular_velocity_body_rad_per_s.y,
                0.0
            )
            && close_double(
                state->angular_velocity_body_rad_per_s.z,
                0.0
            )
            && close_double(state->time_s, 1.0);
}


static int
run_oracle_double(
    drag_oracle_e oracle,
    double step_s,
    size_t step_count,
    double* out_error
)
{
    if (out_error == NULL)
        return EXIT_FAILURE;

    frame_context_double_t frame = {0};
    environment_context_double_t environment = {0};
    bbtc_eb_rigid_body_state_double_t state = {0};

    state.orientation_world_from_body.w = 1.0;

    switch (oracle)
    {
        case DRAG_ORACLE_STATIONARY_1D:
            state.velocity_m_per_s.x = 4.0;
            break;

        case DRAG_ORACLE_MOVING_AIR_1D:
            state.velocity_m_per_s.x = 5.0;
            environment.air_velocity_world_m_per_s.x = 1.0;
            break;

        case DRAG_ORACLE_VECTOR_3D:
            state.position_m.x = 1.0;
            state.position_m.y = -2.0;
            state.position_m.z = 3.0;
            state.velocity_m_per_s.x = 3.0;
            state.velocity_m_per_s.y = -4.0;
            break;

        default:
            return EXIT_FAILURE;
    }

    const bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        config_double(&frame, &environment);
    bbtc_eb_state_derivative_provider_double_t provider = {0};

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || propagate_double(&provider, step_s, step_count, &state)
            != BBTC_STATUS_SUCCESS
        || frame.sample_count != 4 * step_count
        || environment.sample_count != 4 * step_count
        || bbtc_eb_rigid_body_state_validate_double(&state) != BBTC_STATUS_SUCCESS
        || !rotational_invariants_double(&state))
    {
        return EXIT_FAILURE;
    }

    double error = 0.0;

    switch (oracle)
    {
        case DRAG_ORACLE_STATIONARY_1D:
        {
            const double exact_x =
                2.0 * log(3.0);
            const double exact_vx =
                4.0 / 3.0;

            if (!close_double(state.position_m.y, 0.0)
                || !close_double(state.position_m.z, 0.0)
                || !close_double(state.velocity_m_per_s.y, 0.0)
                || !close_double(state.velocity_m_per_s.z, 0.0))
            {
                return EXIT_FAILURE;
            }

            error = fmax(
                fabs(state.position_m.x - exact_x),
                fabs(state.velocity_m_per_s.x - exact_vx)
            );
            break;
        }

        case DRAG_ORACLE_MOVING_AIR_1D:
        {
            const double exact_x =
                1.0 + 2.0 * log(3.0);
            const double exact_vx =
                7.0 / 3.0;

            if (!close_double(state.position_m.y, 0.0)
                || !close_double(state.position_m.z, 0.0)
                || !close_double(state.velocity_m_per_s.y, 0.0)
                || !close_double(state.velocity_m_per_s.z, 0.0))
            {
                return EXIT_FAILURE;
            }

            error = fmax(
                fabs(state.position_m.x - exact_x),
                fabs(state.velocity_m_per_s.x - exact_vx)
            );
            break;
        }

        case DRAG_ORACLE_VECTOR_3D:
        {
            const double logarithm = log(3.5);
            const double exact_rx =
                1.0
                + (6.0 / 5.0) * logarithm;
            const double exact_ry =
                -2.0
                - (8.0 / 5.0) * logarithm;
            const double exact_rz = 3.0;
            const double exact_vx =
                6.0 / 7.0;
            const double exact_vy =
                -8.0 / 7.0;
            const double exact_vz = 0.0;

            if (!close_double(state.position_m.z, exact_rz)
                || !close_double(state.velocity_m_per_s.z, exact_vz))
            {
                return EXIT_FAILURE;
            }

            error = fmax(
                fmax(
                    fmax(
                        fabs(state.position_m.x - exact_rx),
                        fabs(state.position_m.y - exact_ry)
                    ),
                    fabs(state.position_m.z - exact_rz)
                ),
                fmax(
                    fmax(
                        fabs(state.velocity_m_per_s.x - exact_vx),
                        fabs(state.velocity_m_per_s.y - exact_vy)
                    ),
                    fabs(state.velocity_m_per_s.z - exact_vz)
                )
            );
            break;
        }

        default:
            return EXIT_FAILURE;
    }

    *out_error = error;

    return isfinite(error) && error > 0.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
verify_convergence_double(drag_oracle_e oracle)
{
    double error_h0 = 0.0;
    double error_h1 = 0.0;
    double error_h2 = 0.0;

    if (run_oracle_double(
            oracle,
            0.5,
            2,
            &error_h0
        ) != EXIT_SUCCESS
        || run_oracle_double(
            oracle,
            0.25,
            4,
            &error_h1
        ) != EXIT_SUCCESS
        || run_oracle_double(
            oracle,
            0.125,
            8,
            &error_h2
        ) != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return error_h0 > error_h1
            && error_h1 > error_h2
            && error_h0 / error_h1 >= 10.0
            && error_h1 / error_h2 >= 10.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_all_oracles_double(void)
{
    return verify_convergence_double(DRAG_ORACLE_STATIONARY_1D) == EXIT_SUCCESS
            && verify_convergence_double(DRAG_ORACLE_MOVING_AIR_1D) == EXIT_SUCCESS
            && verify_convergence_double(DRAG_ORACLE_VECTOR_3D) == EXIT_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


typedef struct frame_context_long_double_t
{
    size_t sample_count;
}
frame_context_long_double_t;


typedef struct environment_context_long_double_t
{
    size_t sample_count;
    bbtc_eb_vec3_long_double_t air_velocity_world_m_per_s;
}
environment_context_long_double_t;


static bbtc_status_e
sample_frame_long_double(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position_reference_m,
    long double time_s,
    bbtc_eb_reference_frame_sample_long_double_t* out_sample
)
{
    (void)position_reference_m;
    (void)time_s;

    if (context == NULL || out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    frame_context_long_double_t* const frame =
        (frame_context_long_double_t*)context;

    ++frame->sample_count;
    *out_sample = (bbtc_eb_reference_frame_sample_long_double_t){0};

    return BBTC_STATUS_SUCCESS;
}


static bbtc_status_e
sample_environment_long_double(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position_world_m,
    long double time_s,
    bbtc_eb_environment_sample_long_double_t* out_sample
)
{
    (void)position_world_m;
    (void)time_s;

    if (context == NULL || out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    environment_context_long_double_t* const environment =
        (environment_context_long_double_t*)context;

    ++environment->sample_count;

    *out_sample = (bbtc_eb_environment_sample_long_double_t){0};
    out_sample->air_velocity_world_m_per_s =
        environment->air_velocity_world_m_per_s;
    out_sample->temperature_k = 1.0L;
    out_sample->absolute_pressure_pa = 0.0L;
    out_sample->air_density_kg_per_m3 = 2.0L;
    out_sample->speed_of_sound_m_per_s = 10.0L;

    return BBTC_STATUS_SUCCESS;
}


static bbtc_eb_projectile_properties_long_double_t
projectile_long_double(void)
{
    bbtc_eb_projectile_properties_long_double_t projectile = {0};

    projectile.principal_inertia.moment_about_x_kg_m2 = 2.0L;
    projectile.principal_inertia.moment_about_y_kg_m2 = 2.0L;
    projectile.principal_inertia.moment_about_z_kg_m2 = 2.0L;
    projectile.mass_kg = 2.0L;
    projectile.reference_diameter_m = 1.0L;
    projectile.reference_area_m2 = 2.0L;

    return projectile;
}


static bbtc_eb_inertial_constant_drag_provider_config_long_double_t
config_long_double(
    frame_context_long_double_t* frame,
    environment_context_long_double_t* environment
)
{
    bbtc_eb_inertial_constant_drag_provider_config_long_double_t config = {0};

    config.projectile = projectile_long_double();
    config.reference_frame_provider.sample = sample_frame_long_double;
    config.reference_frame_provider.context = frame;
    config.environment_provider.sample = sample_environment_long_double;
    config.environment_provider.context = environment;
    config.drag_model.drag_coefficient = 0.5L;

    return config;
}


static bbtc_status_e
propagate_long_double(
    const bbtc_eb_state_derivative_provider_long_double_t* provider,
    long double step_s,
    size_t step_count,
    bbtc_eb_rigid_body_state_long_double_t* state
)
{
    for (size_t step = 0; step < step_count; ++step)
    {
        const bbtc_status_e status =
            bbtc_eb_rk4_step_long_double(provider, step_s, state);

        if (status != BBTC_STATUS_SUCCESS)
            return status;
    }

    return BBTC_STATUS_SUCCESS;
}


static int
close_long_double(long double actual, long double expected)
{
    if (!isfinite(actual) || !isfinite(expected))
        return 0;

    const long double scale =
        fmaxl(1.0L, fabsl(expected));
    const long double tolerance =
        4096.0L * LDBL_EPSILON * scale;

    return fabsl(actual - expected) <= tolerance;
}


static int
rotational_invariants_long_double(const bbtc_eb_rigid_body_state_long_double_t* state)
{
    return close_long_double(state->orientation_world_from_body.x, 0.0L)
            && close_long_double(state->orientation_world_from_body.y, 0.0L)
            && close_long_double(state->orientation_world_from_body.z, 0.0L)
            && close_long_double(state->orientation_world_from_body.w, 1.0L)
            && close_long_double(
                state->angular_velocity_body_rad_per_s.x,
                0.0L
            )
            && close_long_double(
                state->angular_velocity_body_rad_per_s.y,
                0.0L
            )
            && close_long_double(
                state->angular_velocity_body_rad_per_s.z,
                0.0L
            )
            && close_long_double(state->time_s, 1.0L);
}


static int
run_oracle_long_double(
    drag_oracle_e oracle,
    long double step_s,
    size_t step_count,
    long double* out_error
)
{
    if (out_error == NULL)
        return EXIT_FAILURE;

    frame_context_long_double_t frame = {0};
    environment_context_long_double_t environment = {0};
    bbtc_eb_rigid_body_state_long_double_t state = {0};

    state.orientation_world_from_body.w = 1.0L;

    switch (oracle)
    {
        case DRAG_ORACLE_STATIONARY_1D:
            state.velocity_m_per_s.x = 4.0L;
            break;

        case DRAG_ORACLE_MOVING_AIR_1D:
            state.velocity_m_per_s.x = 5.0L;
            environment.air_velocity_world_m_per_s.x = 1.0L;
            break;

        case DRAG_ORACLE_VECTOR_3D:
            state.position_m.x = 1.0L;
            state.position_m.y = -2.0L;
            state.position_m.z = 3.0L;
            state.velocity_m_per_s.x = 3.0L;
            state.velocity_m_per_s.y = -4.0L;
            break;

        default:
            return EXIT_FAILURE;
    }

    const bbtc_eb_inertial_constant_drag_provider_config_long_double_t config =
        config_long_double(&frame, &environment);
    bbtc_eb_state_derivative_provider_long_double_t provider = {0};

    if (bbtc_eb_inertial_constant_drag_provider_bind_long_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || propagate_long_double(&provider, step_s, step_count, &state)
            != BBTC_STATUS_SUCCESS
        || frame.sample_count != 4 * step_count
        || environment.sample_count != 4 * step_count
        || bbtc_eb_rigid_body_state_validate_long_double(&state) != BBTC_STATUS_SUCCESS
        || !rotational_invariants_long_double(&state))
    {
        return EXIT_FAILURE;
    }

    long double error = 0.0L;

    switch (oracle)
    {
        case DRAG_ORACLE_STATIONARY_1D:
        {
            const long double exact_x =
                2.0L * logl(3.0L);
            const long double exact_vx =
                4.0L / 3.0L;

            if (!close_long_double(state.position_m.y, 0.0L)
                || !close_long_double(state.position_m.z, 0.0L)
                || !close_long_double(state.velocity_m_per_s.y, 0.0L)
                || !close_long_double(state.velocity_m_per_s.z, 0.0L))
            {
                return EXIT_FAILURE;
            }

            error = fmaxl(
                fabsl(state.position_m.x - exact_x),
                fabsl(state.velocity_m_per_s.x - exact_vx)
            );
            break;
        }

        case DRAG_ORACLE_MOVING_AIR_1D:
        {
            const long double exact_x =
                1.0L + 2.0L * logl(3.0L);
            const long double exact_vx =
                7.0L / 3.0L;

            if (!close_long_double(state.position_m.y, 0.0L)
                || !close_long_double(state.position_m.z, 0.0L)
                || !close_long_double(state.velocity_m_per_s.y, 0.0L)
                || !close_long_double(state.velocity_m_per_s.z, 0.0L))
            {
                return EXIT_FAILURE;
            }

            error = fmaxl(
                fabsl(state.position_m.x - exact_x),
                fabsl(state.velocity_m_per_s.x - exact_vx)
            );
            break;
        }

        case DRAG_ORACLE_VECTOR_3D:
        {
            const long double logarithm = logl(3.5L);
            const long double exact_rx =
                1.0L
                + (6.0L / 5.0L) * logarithm;
            const long double exact_ry =
                -2.0L
                - (8.0L / 5.0L) * logarithm;
            const long double exact_rz = 3.0L;
            const long double exact_vx =
                6.0L / 7.0L;
            const long double exact_vy =
                -8.0L / 7.0L;
            const long double exact_vz = 0.0L;

            if (!close_long_double(state.position_m.z, exact_rz)
                || !close_long_double(state.velocity_m_per_s.z, exact_vz))
            {
                return EXIT_FAILURE;
            }

            error = fmaxl(
                fmaxl(
                    fmaxl(
                        fabsl(state.position_m.x - exact_rx),
                        fabsl(state.position_m.y - exact_ry)
                    ),
                    fabsl(state.position_m.z - exact_rz)
                ),
                fmaxl(
                    fmaxl(
                        fabsl(state.velocity_m_per_s.x - exact_vx),
                        fabsl(state.velocity_m_per_s.y - exact_vy)
                    ),
                    fabsl(state.velocity_m_per_s.z - exact_vz)
                )
            );
            break;
        }

        default:
            return EXIT_FAILURE;
    }

    *out_error = error;

    return isfinite(error) && error > 0.0L
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
verify_convergence_long_double(drag_oracle_e oracle)
{
    long double error_h0 = 0.0L;
    long double error_h1 = 0.0L;
    long double error_h2 = 0.0L;

    if (run_oracle_long_double(
            oracle,
            0.5L,
            2,
            &error_h0
        ) != EXIT_SUCCESS
        || run_oracle_long_double(
            oracle,
            0.25L,
            4,
            &error_h1
        ) != EXIT_SUCCESS
        || run_oracle_long_double(
            oracle,
            0.125L,
            8,
            &error_h2
        ) != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return error_h0 > error_h1
            && error_h1 > error_h2
            && error_h0 / error_h1 >= 10.0L
            && error_h1 / error_h2 >= 10.0L
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_all_oracles_long_double(void)
{
    return verify_convergence_long_double(DRAG_ORACLE_STATIONARY_1D) == EXIT_SUCCESS
            && verify_convergence_long_double(DRAG_ORACLE_MOVING_AIR_1D) == EXIT_SUCCESS
            && verify_convergence_long_double(DRAG_ORACLE_VECTOR_3D) == EXIT_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


int
main(void)
{
    if (test_all_oracles_float() != EXIT_SUCCESS
        || test_all_oracles_double() != EXIT_SUCCESS
        || test_all_oracles_long_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

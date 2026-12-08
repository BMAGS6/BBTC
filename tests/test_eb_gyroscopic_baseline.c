/**
 * @file test_eb_gyroscopic_baseline.c
 * @brief EB4.1 independent torque-free gyroscopic propagation certification.
 *
 * This test deliberately adds no EB4 production physics. Its job is to prove
 * that BBTC's already-sealed EB1.1 principal-axis Euler equations, when driven
 * through the already-sealed EB1.2 provider and B11 RK4 integrator, naturally
 * produce ordinary gyroscopic precession.
 *
 * That distinction is architecturally important. Gyroscopic coupling belongs
 * to rigid-body mechanics:
 *
 *     I_x * p_dot = L - (I_z - I_y) * q * r
 *     I_y * q_dot = M - (I_x - I_z) * r * p
 *     I_z * r_dot = N - (I_y - I_x) * p * q
 *
 * For an axisymmetric projectile,
 *
 *     I_x = I_a
 *     I_y = I_z = I_t
 *
 * and zero applied moment, these reduce to
 *
 *     p_dot = 0
 *     q_dot = -Omega * r
 *     r_dot = +Omega * q
 *
 * with
 *
 *     Omega = ((I_a - I_t) / I_t) * p.
 *
 * Therefore the transverse body-rate vector rotates analytically:
 *
 *     p(t) = p0
 *
 *     q(t) = q0*cos(Omega*t) - r0*sin(Omega*t)
 *     r(t) = q0*sin(Omega*t) + r0*cos(Omega*t).
 *
 * The expected values below are constructed directly from these equations with
 * matching-family C math functions. Production EB1.1 rotational-derivative
 * code is never used to manufacture the oracle.
 *
 * The primary fixture frozen by the accepted EB4.1 contract is
 *
 *     I_a = 1 kg*m^2
 *     I_t = 2 kg*m^2
 *     p0  = 2 rad/s
 *     q0  = 1 rad/s
 *     r0  = 0 rad/s
 *
 * which gives Omega = -1 rad/s and, at t = 1 s,
 *
 *     p = 2
 *     q = cos(1)
 *     r = -sin(1).
 *
 * Three power-of-two step sizes are used for each native scalar family. The
 * transverse-state error must decrease at a rate comfortably consistent with
 * fourth-order RK4 convergence. The continuous transverse-norm and rotational-
 * energy invariants are also checked for convergence rather than exact finite-
 * step preservation, because the contract explicitly forbids demanding exact
 * invariant conservation from finite-step RK4.
 *
 * Two guard fixtures accompany the primary oracle:
 *
 * - reversing longitudinal spin must reverse transverse precession direction;
 * - spherical inertia I_a = I_t must remove gyroscopic coupling completely.
 *
 * Together these tests distinguish real Euler gyroscopic mechanics from any
 * future aerodynamic rate damping, Magnus effect, or other EB4 load model.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


/**
 * @brief Zero-inertial-frame B7 sampler for the native-float gyro fixture.
 *
 * The sample contains no gravity and no frame-origin/angular acceleration.
 * Incrementing the counter is diagnostic only; returned physics is independent
 * of callback history. B11 should cause exactly four B10/B7 evaluations per
 * successful RK4 step.
 */
static bbtc_status_e
sample_zero_frame_float(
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

    size_t* const sample_count = (size_t*)context;
    ++*sample_count;

    *out_sample = (bbtc_eb_reference_frame_sample_float_t){0};

    return BBTC_STATUS_SUCCESS;
}


/** @brief Native-double zero-frame sampler with identical test semantics. */
static bbtc_status_e
sample_zero_frame_double(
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

    size_t* const sample_count = (size_t*)context;
    ++*sample_count;

    *out_sample = (bbtc_eb_reference_frame_sample_double_t){0};

    return BBTC_STATUS_SUCCESS;
}


/** @brief Native-long-double zero-frame sampler with identical test semantics. */
static bbtc_status_e
sample_zero_frame_long_double(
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

    size_t* const sample_count = (size_t*)context;
    ++*sample_count;

    *out_sample = (bbtc_eb_reference_frame_sample_long_double_t){0};

    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Construct a valid native-float axisymmetric projectile.
 *
 * Only the principal inertias matter to this torque-free gyroscopic fixture.
 * Positive unit mass/reference geometry are supplied solely to satisfy the
 * already-sealed B3 projectile validity contract.
 */
static bbtc_eb_projectile_properties_float_t
axisymmetric_projectile_float(float axial_inertia, float transverse_inertia)
{
    bbtc_eb_projectile_properties_float_t projectile = {0};

    projectile.principal_inertia.moment_about_x_kg_m2 = axial_inertia;
    projectile.principal_inertia.moment_about_y_kg_m2 = transverse_inertia;
    projectile.principal_inertia.moment_about_z_kg_m2 = transverse_inertia;
    projectile.mass_kg = 1.0f;
    projectile.reference_diameter_m = 1.0f;
    projectile.reference_area_m2 = 1.0f;

    return projectile;
}


/** @brief Native-double counterpart of axisymmetric_projectile_float(). */
static bbtc_eb_projectile_properties_double_t
axisymmetric_projectile_double(double axial_inertia, double transverse_inertia)
{
    bbtc_eb_projectile_properties_double_t projectile = {0};

    projectile.principal_inertia.moment_about_x_kg_m2 = axial_inertia;
    projectile.principal_inertia.moment_about_y_kg_m2 = transverse_inertia;
    projectile.principal_inertia.moment_about_z_kg_m2 = transverse_inertia;
    projectile.mass_kg = 1.0;
    projectile.reference_diameter_m = 1.0;
    projectile.reference_area_m2 = 1.0;

    return projectile;
}


/** @brief Native-long-double counterpart of axisymmetric_projectile_float(). */
static bbtc_eb_projectile_properties_long_double_t
axisymmetric_projectile_long_double(
    long double axial_inertia,
    long double transverse_inertia
)
{
    bbtc_eb_projectile_properties_long_double_t projectile = {0};

    projectile.principal_inertia.moment_about_x_kg_m2 = axial_inertia;
    projectile.principal_inertia.moment_about_y_kg_m2 = transverse_inertia;
    projectile.principal_inertia.moment_about_z_kg_m2 = transverse_inertia;
    projectile.mass_kg = 1.0L;
    projectile.reference_diameter_m = 1.0L;
    projectile.reference_area_m2 = 1.0L;

    return projectile;
}


/**
 * @brief Propagate one native-float torque-free axisymmetric state.
 *
 * The function exercises the complete already-sealed production chain:
 *
 *     B11 RK4
 *       -> B10 provider dispatch
 *         -> EB1.2 inertial-vacuum provider
 *           -> B7 zero inertial-frame sample
 *           -> EB1.1 rigid-body equations.
 *
 * No expected physics is computed here. This helper only executes production
 * code and returns the resulting state for comparison with an external oracle.
 */
static bbtc_status_e
propagate_axisymmetric_float(
    float axial_inertia,
    float transverse_inertia,
    float p0,
    float q0,
    float r0,
    float step_s,
    size_t step_count,
    bbtc_eb_rigid_body_state_float_t* out_state
)
{
    if (out_state == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_state = (bbtc_eb_rigid_body_state_float_t){0};

    size_t sample_count = 0;

    bbtc_eb_inertial_vacuum_provider_config_float_t config = {0};
    config.projectile = axisymmetric_projectile_float(
        axial_inertia,
        transverse_inertia
    );
    config.reference_frame_provider.sample = sample_zero_frame_float;
    config.reference_frame_provider.context = &sample_count;

    bbtc_eb_state_derivative_provider_float_t provider = {0};

    bbtc_status_e status =
        bbtc_eb_inertial_vacuum_provider_bind_float(&config, &provider);

    if (status != BBTC_STATUS_SUCCESS)
        return status;

    bbtc_eb_rigid_body_state_float_t state =
    {
        .orientation_world_from_body = {.w = 1.0f},
        .angular_velocity_body_rad_per_s =
        {
            .x = p0,
            .y = q0,
            .z = r0
        },
        .time_s = 0.0f
    };

    for (size_t step = 0; step < step_count; ++step)
    {
        status = bbtc_eb_rk4_step_float(&provider, step_s, &state);

        if (status != BBTC_STATUS_SUCCESS)
            return status;
    }

    if (sample_count != (size_t)4 * step_count)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    *out_state = state;

    return BBTC_STATUS_SUCCESS;
}


/** @brief Native-double counterpart of propagate_axisymmetric_float(). */
static bbtc_status_e
propagate_axisymmetric_double(
    double axial_inertia,
    double transverse_inertia,
    double p0,
    double q0,
    double r0,
    double step_s,
    size_t step_count,
    bbtc_eb_rigid_body_state_double_t* out_state
)
{
    if (out_state == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_state = (bbtc_eb_rigid_body_state_double_t){0};

    size_t sample_count = 0;

    bbtc_eb_inertial_vacuum_provider_config_double_t config = {0};
    config.projectile = axisymmetric_projectile_double(
        axial_inertia,
        transverse_inertia
    );
    config.reference_frame_provider.sample = sample_zero_frame_double;
    config.reference_frame_provider.context = &sample_count;

    bbtc_eb_state_derivative_provider_double_t provider = {0};

    bbtc_status_e status =
        bbtc_eb_inertial_vacuum_provider_bind_double(&config, &provider);

    if (status != BBTC_STATUS_SUCCESS)
        return status;

    bbtc_eb_rigid_body_state_double_t state =
    {
        .orientation_world_from_body = {.w = 1.0},
        .angular_velocity_body_rad_per_s =
        {
            .x = p0,
            .y = q0,
            .z = r0
        },
        .time_s = 0.0
    };

    for (size_t step = 0; step < step_count; ++step)
    {
        status = bbtc_eb_rk4_step_double(&provider, step_s, &state);

        if (status != BBTC_STATUS_SUCCESS)
            return status;
    }

    if (sample_count != (size_t)4 * step_count)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    *out_state = state;

    return BBTC_STATUS_SUCCESS;
}


/** @brief Native-long-double counterpart of propagate_axisymmetric_float(). */
static bbtc_status_e
propagate_axisymmetric_long_double(
    long double axial_inertia,
    long double transverse_inertia,
    long double p0,
    long double q0,
    long double r0,
    long double step_s,
    size_t step_count,
    bbtc_eb_rigid_body_state_long_double_t* out_state
)
{
    if (out_state == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_state = (bbtc_eb_rigid_body_state_long_double_t){0};

    size_t sample_count = 0;

    bbtc_eb_inertial_vacuum_provider_config_long_double_t config = {0};
    config.projectile = axisymmetric_projectile_long_double(
        axial_inertia,
        transverse_inertia
    );
    config.reference_frame_provider.sample = sample_zero_frame_long_double;
    config.reference_frame_provider.context = &sample_count;

    bbtc_eb_state_derivative_provider_long_double_t provider = {0};

    bbtc_status_e status =
        bbtc_eb_inertial_vacuum_provider_bind_long_double(&config, &provider);

    if (status != BBTC_STATUS_SUCCESS)
        return status;

    bbtc_eb_rigid_body_state_long_double_t state =
    {
        .orientation_world_from_body = {.w = 1.0L},
        .angular_velocity_body_rad_per_s =
        {
            .x = p0,
            .y = q0,
            .z = r0
        },
        .time_s = 0.0L
    };

    for (size_t step = 0; step < step_count; ++step)
    {
        status = bbtc_eb_rk4_step_long_double(&provider, step_s, &state);

        if (status != BBTC_STATUS_SUCCESS)
            return status;
    }

    if (sample_count != (size_t)4 * step_count)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    *out_state = state;

    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Independent native-float transverse-state error against the analytic oracle.
 */
static float
analytic_transverse_error_float(
    const bbtc_eb_rigid_body_state_float_t* state,
    float axial_inertia,
    float transverse_inertia,
    float p0,
    float q0,
    float r0,
    float time_s
)
{
    const float omega =
        ((axial_inertia - transverse_inertia) / transverse_inertia) * p0;
    const float phase = omega * time_s;
    const float cosine = cosf(phase);
    const float sine = sinf(phase);

    const float expected_q = q0 * cosine - r0 * sine;
    const float expected_r = q0 * sine + r0 * cosine;

    return hypotf(
        state->angular_velocity_body_rad_per_s.y - expected_q,
        state->angular_velocity_body_rad_per_s.z - expected_r
    );
}


/** @brief Native-double counterpart of analytic_transverse_error_float(). */
static double
analytic_transverse_error_double(
    const bbtc_eb_rigid_body_state_double_t* state,
    double axial_inertia,
    double transverse_inertia,
    double p0,
    double q0,
    double r0,
    double time_s
)
{
    const double omega =
        ((axial_inertia - transverse_inertia) / transverse_inertia) * p0;
    const double phase = omega * time_s;
    const double cosine = cos(phase);
    const double sine = sin(phase);

    const double expected_q = q0 * cosine - r0 * sine;
    const double expected_r = q0 * sine + r0 * cosine;

    return hypot(
        state->angular_velocity_body_rad_per_s.y - expected_q,
        state->angular_velocity_body_rad_per_s.z - expected_r
    );
}


/** @brief Native-long-double counterpart of analytic_transverse_error_float(). */
static long double
analytic_transverse_error_long_double(
    const bbtc_eb_rigid_body_state_long_double_t* state,
    long double axial_inertia,
    long double transverse_inertia,
    long double p0,
    long double q0,
    long double r0,
    long double time_s
)
{
    const long double omega =
        ((axial_inertia - transverse_inertia) / transverse_inertia) * p0;
    const long double phase = omega * time_s;
    const long double cosine = cosl(phase);
    const long double sine = sinl(phase);

    const long double expected_q = q0 * cosine - r0 * sine;
    const long double expected_r = q0 * sine + r0 * cosine;

    return hypotl(
        state->angular_velocity_body_rad_per_s.y - expected_q,
        state->angular_velocity_body_rad_per_s.z - expected_r
    );
}


/**
 * @brief Continuous transverse invariant q^2+r^2 for native float.
 */
static float
transverse_invariant_float(const bbtc_eb_rigid_body_state_float_t* state)
{
    const float q = state->angular_velocity_body_rad_per_s.y;
    const float r = state->angular_velocity_body_rad_per_s.z;

    return q * q + r * r;
}


/** @brief Native-double counterpart of transverse_invariant_float(). */
static double
transverse_invariant_double(const bbtc_eb_rigid_body_state_double_t* state)
{
    const double q = state->angular_velocity_body_rad_per_s.y;
    const double r = state->angular_velocity_body_rad_per_s.z;

    return q * q + r * r;
}


/** @brief Native-long-double counterpart of transverse_invariant_float(). */
static long double
transverse_invariant_long_double(
    const bbtc_eb_rigid_body_state_long_double_t* state
)
{
    const long double q = state->angular_velocity_body_rad_per_s.y;
    const long double r = state->angular_velocity_body_rad_per_s.z;

    return q * q + r * r;
}


/**
 * @brief Continuous torque-free rotational kinetic energy for native float.
 */
static float
rotational_energy_float(
    const bbtc_eb_rigid_body_state_float_t* state,
    float axial_inertia,
    float transverse_inertia
)
{
    const float p = state->angular_velocity_body_rad_per_s.x;
    const float transverse = transverse_invariant_float(state);

    return 0.5f * axial_inertia * p * p
        + 0.5f * transverse_inertia * transverse;
}


/** @brief Native-double counterpart of rotational_energy_float(). */
static double
rotational_energy_double(
    const bbtc_eb_rigid_body_state_double_t* state,
    double axial_inertia,
    double transverse_inertia
)
{
    const double p = state->angular_velocity_body_rad_per_s.x;
    const double transverse = transverse_invariant_double(state);

    return 0.5 * axial_inertia * p * p
        + 0.5 * transverse_inertia * transverse;
}


/** @brief Native-long-double counterpart of rotational_energy_float(). */
static long double
rotational_energy_long_double(
    const bbtc_eb_rigid_body_state_long_double_t* state,
    long double axial_inertia,
    long double transverse_inertia
)
{
    const long double p = state->angular_velocity_body_rad_per_s.x;
    const long double transverse = transverse_invariant_long_double(state);

    return 0.5L * axial_inertia * p * p
        + 0.5L * transverse_inertia * transverse;
}


/**
 * @brief Verify the frozen primary fixture directly at the EB1.1 derivative layer.
 *
 * At t=0 the primary fixture has r=0, so
 *
 *     p_dot = 0
 *     q_dot = 0
 *     r_dot = -1.
 *
 * These values are binary-exact. Testing them before propagation makes the
 * Euler-equation sign convention independently visible instead of relying only
 * on an integrated trajectory.
 */
static int
test_primary_initial_derivative_all_families(void)
{
    const bbtc_eb_reference_frame_sample_float_t frame_f = {0};
    const bbtc_eb_force_moment_float_t load_f = {0};
    const bbtc_eb_projectile_properties_float_t projectile_f =
        axisymmetric_projectile_float(1.0f, 2.0f);
    const bbtc_eb_rigid_body_state_float_t state_f =
    {
        .orientation_world_from_body = {.w = 1.0f},
        .angular_velocity_body_rad_per_s = {.x = 2.0f, .y = 1.0f}
    };
    bbtc_eb_rigid_body_state_derivative_float_t derivative_f = {0};

    if (bbtc_eb_inertial_vacuum_derivative_evaluate_float(
            &state_f,
            &projectile_f,
            &frame_f,
            &load_f,
            &derivative_f
        ) != BBTC_STATUS_SUCCESS
        || derivative_f.angular_velocity_derivative_body_rad_per_s2.x != 0.0f
        || derivative_f.angular_velocity_derivative_body_rad_per_s2.y != 0.0f
        || derivative_f.angular_velocity_derivative_body_rad_per_s2.z != -1.0f)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_reference_frame_sample_double_t frame_d = {0};
    const bbtc_eb_force_moment_double_t load_d = {0};
    const bbtc_eb_projectile_properties_double_t projectile_d =
        axisymmetric_projectile_double(1.0, 2.0);
    const bbtc_eb_rigid_body_state_double_t state_d =
    {
        .orientation_world_from_body = {.w = 1.0},
        .angular_velocity_body_rad_per_s = {.x = 2.0, .y = 1.0}
    };
    bbtc_eb_rigid_body_state_derivative_double_t derivative_d = {0};

    if (bbtc_eb_inertial_vacuum_derivative_evaluate_double(
            &state_d,
            &projectile_d,
            &frame_d,
            &load_d,
            &derivative_d
        ) != BBTC_STATUS_SUCCESS
        || derivative_d.angular_velocity_derivative_body_rad_per_s2.x != 0.0
        || derivative_d.angular_velocity_derivative_body_rad_per_s2.y != 0.0
        || derivative_d.angular_velocity_derivative_body_rad_per_s2.z != -1.0)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_reference_frame_sample_long_double_t frame_l = {0};
    const bbtc_eb_force_moment_long_double_t load_l = {0};
    const bbtc_eb_projectile_properties_long_double_t projectile_l =
        axisymmetric_projectile_long_double(1.0L, 2.0L);
    const bbtc_eb_rigid_body_state_long_double_t state_l =
    {
        .orientation_world_from_body = {.w = 1.0L},
        .angular_velocity_body_rad_per_s = {.x = 2.0L, .y = 1.0L}
    };
    bbtc_eb_rigid_body_state_derivative_long_double_t derivative_l = {0};

    return bbtc_eb_inertial_vacuum_derivative_evaluate_long_double(
               &state_l,
               &projectile_l,
               &frame_l,
               &load_l,
               &derivative_l
           ) == BBTC_STATUS_SUCCESS
            && derivative_l.angular_velocity_derivative_body_rad_per_s2.x == 0.0L
            && derivative_l.angular_velocity_derivative_body_rad_per_s2.y == 0.0L
            && derivative_l.angular_velocity_derivative_body_rad_per_s2.z == -1.0L
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify primary-fixture RK4 convergence in native float.
 *
 * With final time fixed at exactly one second, step sizes 1/4, 1/8, and 1/16
 * produce successively refined trajectories. True fourth-order convergence
 * approaches a factor of sixteen per halving. The test requires only a factor
 * of eight so ordinary floating-point rounding does not masquerade as a physics
 * failure, while still decisively rejecting first/second-order behavior.
 */
static int
test_primary_convergence_float(void)
{
    bbtc_eb_rigid_body_state_float_t coarse = {0};
    bbtc_eb_rigid_body_state_float_t medium = {0};
    bbtc_eb_rigid_body_state_float_t fine = {0};

    if (propagate_axisymmetric_float(
            1.0f, 2.0f, 2.0f, 1.0f, 0.0f, 0.25f, 4, &coarse
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_float(
            1.0f, 2.0f, 2.0f, 1.0f, 0.0f, 0.125f, 8, &medium
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_float(
            1.0f, 2.0f, 2.0f, 1.0f, 0.0f, 0.0625f, 16, &fine
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (coarse.time_s != 1.0f || medium.time_s != 1.0f || fine.time_s != 1.0f
        || coarse.angular_velocity_body_rad_per_s.x != 2.0f
        || medium.angular_velocity_body_rad_per_s.x != 2.0f
        || fine.angular_velocity_body_rad_per_s.x != 2.0f)
    {
        return EXIT_FAILURE;
    }

    const float coarse_error = analytic_transverse_error_float(
        &coarse, 1.0f, 2.0f, 2.0f, 1.0f, 0.0f, 1.0f
    );
    const float medium_error = analytic_transverse_error_float(
        &medium, 1.0f, 2.0f, 2.0f, 1.0f, 0.0f, 1.0f
    );
    const float fine_error = analytic_transverse_error_float(
        &fine, 1.0f, 2.0f, 2.0f, 1.0f, 0.0f, 1.0f
    );

    if (!isfinite(coarse_error)
        || !isfinite(medium_error)
        || !isfinite(fine_error)
        || !(coarse_error > 8.0f * medium_error)
        || !(medium_error > 8.0f * fine_error))
    {
        return EXIT_FAILURE;
    }

    const float coarse_invariant_error =
        fabsf(transverse_invariant_float(&coarse) - 1.0f);
    const float medium_invariant_error =
        fabsf(transverse_invariant_float(&medium) - 1.0f);
    const float fine_invariant_error =
        fabsf(transverse_invariant_float(&fine) - 1.0f);

    if (!(medium_invariant_error < coarse_invariant_error)
        || !(fine_invariant_error <= medium_invariant_error))
    {
        return EXIT_FAILURE;
    }

    const float coarse_energy_error =
        fabsf(rotational_energy_float(&coarse, 1.0f, 2.0f) - 3.0f);
    const float medium_energy_error =
        fabsf(rotational_energy_float(&medium, 1.0f, 2.0f) - 3.0f);
    const float fine_energy_error =
        fabsf(rotational_energy_float(&fine, 1.0f, 2.0f) - 3.0f);

    return medium_energy_error < coarse_energy_error
            && fine_energy_error <= medium_energy_error
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/** @brief Native-double counterpart of test_primary_convergence_float(). */
static int
test_primary_convergence_double(void)
{
    bbtc_eb_rigid_body_state_double_t coarse = {0};
    bbtc_eb_rigid_body_state_double_t medium = {0};
    bbtc_eb_rigid_body_state_double_t fine = {0};

    if (propagate_axisymmetric_double(
            1.0, 2.0, 2.0, 1.0, 0.0, 0.25, 4, &coarse
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_double(
            1.0, 2.0, 2.0, 1.0, 0.0, 0.125, 8, &medium
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_double(
            1.0, 2.0, 2.0, 1.0, 0.0, 0.0625, 16, &fine
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (coarse.time_s != 1.0 || medium.time_s != 1.0 || fine.time_s != 1.0
        || coarse.angular_velocity_body_rad_per_s.x != 2.0
        || medium.angular_velocity_body_rad_per_s.x != 2.0
        || fine.angular_velocity_body_rad_per_s.x != 2.0)
    {
        return EXIT_FAILURE;
    }

    const double coarse_error = analytic_transverse_error_double(
        &coarse, 1.0, 2.0, 2.0, 1.0, 0.0, 1.0
    );
    const double medium_error = analytic_transverse_error_double(
        &medium, 1.0, 2.0, 2.0, 1.0, 0.0, 1.0
    );
    const double fine_error = analytic_transverse_error_double(
        &fine, 1.0, 2.0, 2.0, 1.0, 0.0, 1.0
    );

    if (!isfinite(coarse_error)
        || !isfinite(medium_error)
        || !isfinite(fine_error)
        || !(coarse_error > 8.0 * medium_error)
        || !(medium_error > 8.0 * fine_error))
    {
        return EXIT_FAILURE;
    }

    const double coarse_invariant_error =
        fabs(transverse_invariant_double(&coarse) - 1.0);
    const double medium_invariant_error =
        fabs(transverse_invariant_double(&medium) - 1.0);
    const double fine_invariant_error =
        fabs(transverse_invariant_double(&fine) - 1.0);

    if (!(medium_invariant_error < coarse_invariant_error)
        || !(fine_invariant_error < medium_invariant_error))
    {
        return EXIT_FAILURE;
    }

    const double coarse_energy_error =
        fabs(rotational_energy_double(&coarse, 1.0, 2.0) - 3.0);
    const double medium_energy_error =
        fabs(rotational_energy_double(&medium, 1.0, 2.0) - 3.0);
    const double fine_energy_error =
        fabs(rotational_energy_double(&fine, 1.0, 2.0) - 3.0);

    return medium_energy_error < coarse_energy_error
            && fine_energy_error < medium_energy_error
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/** @brief Native-long-double counterpart of test_primary_convergence_float(). */
static int
test_primary_convergence_long_double(void)
{
    bbtc_eb_rigid_body_state_long_double_t coarse = {0};
    bbtc_eb_rigid_body_state_long_double_t medium = {0};
    bbtc_eb_rigid_body_state_long_double_t fine = {0};

    if (propagate_axisymmetric_long_double(
            1.0L, 2.0L, 2.0L, 1.0L, 0.0L, 0.25L, 4, &coarse
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_long_double(
            1.0L, 2.0L, 2.0L, 1.0L, 0.0L, 0.125L, 8, &medium
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_long_double(
            1.0L, 2.0L, 2.0L, 1.0L, 0.0L, 0.0625L, 16, &fine
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (coarse.time_s != 1.0L || medium.time_s != 1.0L || fine.time_s != 1.0L
        || coarse.angular_velocity_body_rad_per_s.x != 2.0L
        || medium.angular_velocity_body_rad_per_s.x != 2.0L
        || fine.angular_velocity_body_rad_per_s.x != 2.0L)
    {
        return EXIT_FAILURE;
    }

    const long double coarse_error = analytic_transverse_error_long_double(
        &coarse, 1.0L, 2.0L, 2.0L, 1.0L, 0.0L, 1.0L
    );
    const long double medium_error = analytic_transverse_error_long_double(
        &medium, 1.0L, 2.0L, 2.0L, 1.0L, 0.0L, 1.0L
    );
    const long double fine_error = analytic_transverse_error_long_double(
        &fine, 1.0L, 2.0L, 2.0L, 1.0L, 0.0L, 1.0L
    );

    if (!isfinite(coarse_error)
        || !isfinite(medium_error)
        || !isfinite(fine_error)
        || !(coarse_error > 8.0L * medium_error)
        || !(medium_error > 8.0L * fine_error))
    {
        return EXIT_FAILURE;
    }

    const long double coarse_invariant_error =
        fabsl(transverse_invariant_long_double(&coarse) - 1.0L);
    const long double medium_invariant_error =
        fabsl(transverse_invariant_long_double(&medium) - 1.0L);
    const long double fine_invariant_error =
        fabsl(transverse_invariant_long_double(&fine) - 1.0L);

    if (!(medium_invariant_error < coarse_invariant_error)
        || !(fine_invariant_error < medium_invariant_error))
    {
        return EXIT_FAILURE;
    }

    const long double coarse_energy_error =
        fabsl(rotational_energy_long_double(&coarse, 1.0L, 2.0L) - 3.0L);
    const long double medium_energy_error =
        fabsl(rotational_energy_long_double(&medium, 1.0L, 2.0L) - 3.0L);
    const long double fine_energy_error =
        fabsl(rotational_energy_long_double(&fine, 1.0L, 2.0L) - 3.0L);

    return medium_energy_error < coarse_energy_error
            && fine_energy_error < medium_energy_error
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify longitudinal-spin sign reversal in every native family.
 *
 * Replacing p0 by -p0 changes Omega to -Omega while leaving the transverse
 * initial condition unchanged. The q history is therefore even in the spin
 * sign and the r history is odd. The propagated states must exhibit that
 * reversal and must agree with their independent analytic oracles.
 */
static int
test_spin_sign_reversal(void)
{
    bbtc_eb_rigid_body_state_float_t positive_f = {0};
    bbtc_eb_rigid_body_state_float_t negative_f = {0};

    if (propagate_axisymmetric_float(
            1.0f, 2.0f, 2.0f, 1.0f, 0.0f, 0.0625f, 16, &positive_f
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_float(
            1.0f, 2.0f, -2.0f, 1.0f, 0.0f, 0.0625f, 16, &negative_f
        ) != BBTC_STATUS_SUCCESS
        || !(positive_f.angular_velocity_body_rad_per_s.z < 0.0f)
        || !(negative_f.angular_velocity_body_rad_per_s.z > 0.0f))
    {
        return EXIT_FAILURE;
    }

    const float tolerance_f = 64.0f * FLT_EPSILON;

    if (fabsf(
            positive_f.angular_velocity_body_rad_per_s.y
            - negative_f.angular_velocity_body_rad_per_s.y
        ) > tolerance_f
        || fabsf(
            positive_f.angular_velocity_body_rad_per_s.z
            + negative_f.angular_velocity_body_rad_per_s.z
        ) > tolerance_f
        || analytic_transverse_error_float(
            &positive_f, 1.0f, 2.0f, 2.0f, 1.0f, 0.0f, 1.0f
        ) > 64.0f * FLT_EPSILON
        || analytic_transverse_error_float(
            &negative_f, 1.0f, 2.0f, -2.0f, 1.0f, 0.0f, 1.0f
        ) > 64.0f * FLT_EPSILON)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_rigid_body_state_double_t positive_d = {0};
    bbtc_eb_rigid_body_state_double_t negative_d = {0};

    if (propagate_axisymmetric_double(
            1.0, 2.0, 2.0, 1.0, 0.0, 0.0625, 16, &positive_d
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_double(
            1.0, 2.0, -2.0, 1.0, 0.0, 0.0625, 16, &negative_d
        ) != BBTC_STATUS_SUCCESS
        || !(positive_d.angular_velocity_body_rad_per_s.z < 0.0)
        || !(negative_d.angular_velocity_body_rad_per_s.z > 0.0))
    {
        return EXIT_FAILURE;
    }

    const double tolerance_d = 64.0 * DBL_EPSILON;

    if (fabs(
            positive_d.angular_velocity_body_rad_per_s.y
            - negative_d.angular_velocity_body_rad_per_s.y
        ) > tolerance_d
        || fabs(
            positive_d.angular_velocity_body_rad_per_s.z
            + negative_d.angular_velocity_body_rad_per_s.z
        ) > tolerance_d)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_rigid_body_state_long_double_t positive_l = {0};
    bbtc_eb_rigid_body_state_long_double_t negative_l = {0};

    if (propagate_axisymmetric_long_double(
            1.0L, 2.0L, 2.0L, 1.0L, 0.0L, 0.0625L, 16, &positive_l
        ) != BBTC_STATUS_SUCCESS
        || propagate_axisymmetric_long_double(
            1.0L, 2.0L, -2.0L, 1.0L, 0.0L, 0.0625L, 16, &negative_l
        ) != BBTC_STATUS_SUCCESS
        || !(positive_l.angular_velocity_body_rad_per_s.z < 0.0L)
        || !(negative_l.angular_velocity_body_rad_per_s.z > 0.0L))
    {
        return EXIT_FAILURE;
    }

    const long double tolerance_l = 64.0L * LDBL_EPSILON;

    return fabsl(
               positive_l.angular_velocity_body_rad_per_s.y
               - negative_l.angular_velocity_body_rad_per_s.y
           ) <= tolerance_l
            && fabsl(
                   positive_l.angular_velocity_body_rad_per_s.z
                   + negative_l.angular_velocity_body_rad_per_s.z
               ) <= tolerance_l
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verify that spherical inertia removes gyroscopic coupling exactly.
 *
 * With I_a = I_t, Omega is identically zero. Zero applied moment must therefore
 * leave all three body-rate components unchanged. Nonzero q0 and r0 are chosen
 * deliberately so a spurious coupling term cannot hide behind a zero component.
 */
static int
test_spherical_inertia_no_coupling(void)
{
    bbtc_eb_rigid_body_state_float_t state_f = {0};

    if (propagate_axisymmetric_float(
            2.0f, 2.0f, 2.0f, 1.0f, -0.5f, 0.125f, 8, &state_f
        ) != BBTC_STATUS_SUCCESS
        || state_f.angular_velocity_body_rad_per_s.x != 2.0f
        || state_f.angular_velocity_body_rad_per_s.y != 1.0f
        || state_f.angular_velocity_body_rad_per_s.z != -0.5f)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_rigid_body_state_double_t state_d = {0};

    if (propagate_axisymmetric_double(
            2.0, 2.0, 2.0, 1.0, -0.5, 0.125, 8, &state_d
        ) != BBTC_STATUS_SUCCESS
        || state_d.angular_velocity_body_rad_per_s.x != 2.0
        || state_d.angular_velocity_body_rad_per_s.y != 1.0
        || state_d.angular_velocity_body_rad_per_s.z != -0.5)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_rigid_body_state_long_double_t state_l = {0};

    return propagate_axisymmetric_long_double(
               2.0L, 2.0L, 2.0L, 1.0L, -0.5L, 0.125L, 8, &state_l
           ) == BBTC_STATUS_SUCCESS
            && state_l.angular_velocity_body_rad_per_s.x == 2.0L
            && state_l.angular_velocity_body_rad_per_s.y == 1.0L
            && state_l.angular_velocity_body_rad_per_s.z == -0.5L
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


int main(void)
{
    if (test_primary_initial_derivative_all_families() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_primary_convergence_float() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_primary_convergence_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_primary_convergence_long_double() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (test_spin_sign_reversal() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    return test_spherical_inertia_no_coupling();
}

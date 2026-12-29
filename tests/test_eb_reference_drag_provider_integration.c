/**
 * @file
 * @brief Drag-1b4 integration test through inertial_aerodynamic_provider.
 *
 * Verifies that a reference-drag coefficient provider composes into the
 * full EB3.5 inertial aerodynamic derivative pipeline and produces the
 * expected drag acceleration in a simple atmospheric case.
 *
 * Scenario:
 *   - Projectile: mass 1 kg, reference diameter 0.01 m, reference area
 *     pi * (0.005)^2 = 7.8539816339744831e-5 m^2, diagonal principal
 *     inertia (1e-4, 1e-3, 1e-3) kg*m^2. Inertia-triangle inequalities
 *     hold: 1e-4 + 1e-3 >= 1e-3, 1e-3 + 1e-3 >= 1e-4, etc.
 *   - Rigid-body state: at origin, moving 800 m/s along body +X,
 *     identity orientation, zero body angular velocity.
 *   - Environment: standard sea-level density/temperature/pressure,
 *     speed of sound 340 m/s, zero wind. Relative-air velocity == world
 *     velocity == (800, 0, 0) m/s, so Mach == 800/340.
 *   - Reference frame: inertial (zero origin acceleration, zero angular
 *     velocity, zero angular acceleration), gravity along world -Z,
 *     magnitude 9.80665 m/s^2.
 *   - Reference-drag provider: G7, form factor 1.0.
 *
 * Expected:
 *   - Angle of attack == 0, sideslip == 0 exactly -> applicability is
 *     NONE_REPORTED.
 *   - C_X = -Cd_G7(Mach), all other coefficients zero.
 *   - Aerodynamic force x = -q * S_ref * Cd_G7(Mach), q = 0.5*rho*v^2.
 *   - Velocity derivative x = F_x / mass (negative).
 *   - Velocity derivative z = -9.80665 (gravity).
 *   - Position derivative = world velocity (800, 0, 0).
 *
 * After rotating the body about Y by -alpha (alpha = 0.001 rad), the
 * angle of attack becomes -alpha (nonzero), and the applicability flag
 * flips to REQUESTED_EFFECT_APPROXIMATED.
 */
#include <bbtc/external_ballistics/reference_drag_provider.h>
#include <bbtc/external_ballistics/reference_drag_builtin.h>
#include <bbtc/external_ballistics/inertial_aerodynamic_provider.h>

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#define REQUIRE(EXPR)                                                       \
    do                                                                      \
    {                                                                       \
        if (!(EXPR))                                                        \
        {                                                                   \
            fprintf(stderr, "%s:%d: %s failed\n",                           \
                    __FILE__, __LINE__, #EXPR);                             \
            return 0;                                                       \
        }                                                                   \
    } while (0)


/* Constant sea-level-like atmosphere with zero wind. Temperature must
 * be strictly positive and pressure nonnegative per environment.h. */
static const bbtc_eb_environment_sample_double_t k_atmosphere =
{
    .air_velocity_world_m_per_s = { 0.0, 0.0, 0.0 },
    .temperature_k              = 288.15,
    .absolute_pressure_pa       = 101325.0,
    .air_density_kg_per_m3      = 1.225,
    .speed_of_sound_m_per_s     = 340.0
};

static bbtc_status_e
sample_atmosphere(const void* const context,
                  const bbtc_eb_vec3_double_t* const position_m,
                  const double time_s,
                  bbtc_eb_environment_sample_double_t* const out_sample)
{
    (void)context;
    (void)position_m;
    (void)time_s;
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;
    *out_sample = k_atmosphere;
    return BBTC_STATUS_SUCCESS;
}


/* Inertial reference frame: zero translation acceleration, zero
 * rotation, gravity along world -Z. */
static const bbtc_eb_reference_frame_sample_double_t k_inertial_frame =
{
    .gravitational_acceleration_reference_m_per_s2            = { 0.0, 0.0, -9.80665 },
    .reference_frame_origin_acceleration_reference_m_per_s2   = { 0.0, 0.0, 0.0 },
    .reference_frame_angular_velocity_reference_rad_per_s     = { 0.0, 0.0, 0.0 },
    .reference_frame_angular_acceleration_reference_rad_per_s2 = { 0.0, 0.0, 0.0 }
};

static bbtc_status_e
sample_inertial_frame(const void* const context,
                      const bbtc_eb_vec3_double_t* const position_m,
                      const double time_s,
                      bbtc_eb_reference_frame_sample_double_t* const out_sample)
{
    (void)context;
    (void)position_m;
    (void)time_s;
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;
    *out_sample = k_inertial_frame;
    return BBTC_STATUS_SUCCESS;
}


static int test_full_pipeline_double(void)
{
    /* Reference-drag provider: G7, form factor 1. */
    bbtc_eb_reference_drag_provider_config_double_t rd_cfg =
    {
        .model = BBTC_EB_REFERENCE_DRAG_G7,
        .form_factor = 1.0
    };
    bbtc_eb_aerodynamic_coefficient_provider_double_t coef_provider = {0};
    REQUIRE(bbtc_eb_reference_drag_provider_bind_double(
        &rd_cfg, &coef_provider) == BBTC_STATUS_SUCCESS);

    /* Environment and reference-frame providers. */
    bbtc_eb_environment_provider_double_t env_provider =
    {
        .sample = &sample_atmosphere,
        .context = NULL
    };
    bbtc_eb_reference_frame_provider_double_t frame_provider =
    {
        .sample = &sample_inertial_frame,
        .context = NULL
    };

    /* Projectile: 1 kg, 10 mm diameter, axisymmetric-like inertia. */
    const double diameter_m = 0.010;
    const double area_m2 = 3.14159265358979323846 * 0.005 * 0.005;
    bbtc_eb_projectile_properties_double_t projectile =
    {
        .principal_inertia =
        {
            .moment_about_x_kg_m2 = 1.0e-4,
            .moment_about_y_kg_m2 = 1.0e-3,
            .moment_about_z_kg_m2 = 1.0e-3
        },
        .mass_kg              = 1.0,
        .reference_diameter_m = diameter_m,
        .reference_area_m2    = area_m2
    };

    /* Constant physical force/moment: zero. */
    bbtc_eb_force_moment_double_t constant_force_moment = {0};

    /* Full EB3.5 configuration. */
    bbtc_eb_inertial_aerodynamic_provider_config_double_t config =
    {
        .projectile = projectile,
        .constant_force_moment = constant_force_moment,
        .reference_frame_provider = frame_provider,
        .environment_provider = env_provider,
        .aerodynamic_coefficient_provider = coef_provider
    };

    /* Rigid-body state: 800 m/s along body +X, identity orientation.
     * Note: quaternion field order is (x, y, z, w); identity is w=1. */
    bbtc_eb_rigid_body_state_double_t state = {0};
    state.position_m = (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    state.velocity_m_per_s = (bbtc_eb_vec3_double_t){ 800.0, 0.0, 0.0 };
    state.orientation_world_from_body = (bbtc_eb_quat_double_t)
        { .x = 0.0, .y = 0.0, .z = 0.0, .w = 1.0 };
    state.angular_velocity_body_rad_per_s =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    state.time_s = 0.0;

    /* Evaluate. */
    bbtc_eb_inertial_aerodynamic_result_double_t result = {0};
    const bbtc_status_e status =
        bbtc_eb_inertial_aerodynamic_evaluate_double(&config, &state, &result);
    REQUIRE(status == BBTC_STATUS_SUCCESS);

    /* Zero-angle flight: applicability should be NONE_REPORTED. */
    REQUIRE(result.applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED);

    /* Position derivative equals world velocity exactly (straight copy). */
    REQUIRE(result.derivative.position_derivative_reference_m_per_s.x == 800.0);
    REQUIRE(result.derivative.position_derivative_reference_m_per_s.y == 0.0);
    REQUIRE(result.derivative.position_derivative_reference_m_per_s.z == 0.0);

    /* Compute expected drag acceleration independently. */
    const double speed = 800.0;
    const double sound_speed = 340.0;
    const double mach = speed / sound_speed;
    const double rho = 1.225;
    const double q = 0.5 * rho * speed * speed;

    double cd_ref = 0.0;
    REQUIRE(bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G7, mach, &cd_ref)
        == BBTC_STATUS_SUCCESS);

    const double cd_actual = 1.0 * cd_ref;
    const double drag_force_x = -q * area_m2 * cd_actual;
    const double expected_ax = drag_force_x / 1.0;

    /* Relative tolerance: the two paths compute the drag product in
     * different orders (built-in -> adapter -> EB3.4 -> EB1.1 versus
     * direct product here). A few ULP of difference is expected; the
     * tolerance is loose enough to allow that but tight enough to catch
     * sign errors, wrong model selection, or factor-of-2 mistakes. */
    REQUIRE(fabs(result.derivative.velocity_derivative_reference_m_per_s2.x
                 - expected_ax)
            <= fabs(expected_ax) * 1e-6);

    /* Lateral velocity derivative is zero (no transverse force). */
    REQUIRE(result.derivative.velocity_derivative_reference_m_per_s2.y == 0.0);

    /* z velocity derivative is gravity alone (drag is purely axial). */
    REQUIRE(fabs(result.derivative.velocity_derivative_reference_m_per_s2.z
                 - (-9.80665))
            <= 1e-10);

    /* Perturb body orientation so velocity is slightly off body +X.
     * Rotation about Y by -alpha maps body +X to (cos(alpha), 0,
     * sin(alpha)) in world, so v_body = (800*cos, 0, -800*sin) and
     * angle_of_attack = atan2(-800*sin, 800*cos) = -alpha, nonzero. */
    const double alpha = 0.001;
    state.orientation_world_from_body = (bbtc_eb_quat_double_t)
        { .x = 0.0,
          .y = -sin(alpha * 0.5),
          .z = 0.0,
          .w = cos(alpha * 0.5) };

    REQUIRE(bbtc_eb_inertial_aerodynamic_evaluate_double(
        &config, &state, &result) == BBTC_STATUS_SUCCESS);
    REQUIRE(result.applicability_flags
            == BBTC_APPLICABILITY_REQUESTED_EFFECT_APPROXIMATED);

    return 1;
}


int main(void)
{
    if (!test_full_pipeline_double())
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}

/**
 * @file test_eb_trajectory.c
 * @brief Trajectory-1 facade black-box regression tests.
 */
#include <bbtc/external_ballistics/trajectory.h>

#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <math.h>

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


static bbtc_eb_trajectory_input_double_t make_common_input(void)
{
    bbtc_eb_trajectory_input_double_t in = {0};
    in.projectile.principal_inertia.moment_about_x_kg_m2 = 1.0e-4;
    in.projectile.principal_inertia.moment_about_y_kg_m2 = 1.0e-3;
    in.projectile.principal_inertia.moment_about_z_kg_m2 = 1.0e-3;
    in.projectile.mass_kg = 1.0;
    in.projectile.reference_diameter_m = 0.010;
    in.projectile.reference_area_m2 =
        3.14159265358979323846 * 0.005 * 0.005;

    in.model                   = BBTC_EB_REFERENCE_DRAG_G7;
    in.form_factor             = 1.0;
    in.muzzle_velocity_m_per_s = 800.0;
    in.launch_elevation_rad    = 5.0 * 3.14159265358979323846 / 180.0;
    in.launch_azimuth_rad      = 0.0;
    in.origin_position_m       = (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };

    in.atmosphere.air_velocity_world_m_per_s = (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    in.atmosphere.temperature_k              = 288.15;
    in.atmosphere.absolute_pressure_pa       = 101325.0;
    in.atmosphere.air_density_kg_per_m3      = 1.225;
    in.atmosphere.speed_of_sound_m_per_s     = 340.0;

    in.reference_frame.gravitational_acceleration_reference_m_per_s2 =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, -9.80665 };
    in.reference_frame.reference_frame_origin_acceleration_reference_m_per_s2 =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    in.reference_frame.reference_frame_angular_velocity_reference_rad_per_s =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    in.reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2 =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };

    in.ground_z_m        = 0.0;
    in.max_time_s        = 30.0;
    in.max_distance_m    = 100000.0;
    in.sample_interval_s = 0.05;
    return in;
}


static int test_vacuum_matches_analytic(void)
{
    /* Vacuum: density 0, speed of sound 0. Analytic parabola. */
    bbtc_eb_trajectory_input_double_t in = make_common_input();
    in.atmosphere.air_density_kg_per_m3 = 0.0;
    in.atmosphere.absolute_pressure_pa = 0.0;
    in.atmosphere.speed_of_sound_m_per_s = 0.0;
    in.max_time_s = 30.0;

    /* Verify initial state z > 0 so the projectile is in the air. */
    in.origin_position_m.z = 100.0;

    enum { CAP = 2048 };
    bbtc_eb_trajectory_sample_double_t samples[CAP];
    bbtc_eb_trajectory_result_double_t result = {0};

    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, CAP, &result)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(result.termination == BBTC_EB_TRAJECTORY_GROUND_IMPACT);

    /* Analytic: vy = 800*sin(5°) = 69.7 m/s. Max height relative to
     * launch = 100 + vy²/(2g) ≈ 100 + 247.9 = 347.9 m. */
    const double vy = 800.0 * sin(5.0 * 3.14159265358979323846 / 180.0);
    const double expected_max_height = 100.0 + vy * vy / (2.0 * 9.80665);
    REQUIRE(fabs(result.max_height_m - expected_max_height)
            / expected_max_height < 0.01);

    /* Analytic: final z = 0; time when z=0: solve 100 + vy*t - 0.5*g*t². */
    const double expected_time =
        (vy + sqrt(vy * vy + 2.0 * 9.80665 * 100.0)) / 9.80665;
    REQUIRE(fabs(result.flight_time_s - expected_time) / expected_time < 0.01);

    /* Analytic: range = 800*cos(5°) * time. */
    const double vx = 800.0 * cos(5.0 * 3.14159265358979323846 / 180.0);
    const double expected_range = vx * expected_time;
    REQUIRE(fabs(result.max_range_m - expected_range) / expected_range < 0.01);

    return 1;
}


static int test_drag_shortens_trajectory(void)
{
    /* Drag should reduce max height and range vs vacuum. */
    bbtc_eb_trajectory_input_double_t in_vacuum = make_common_input();
    in_vacuum.origin_position_m.z = 100.0;
    in_vacuum.atmosphere.air_density_kg_per_m3 = 0.0;
    in_vacuum.atmosphere.absolute_pressure_pa = 0.0;
    in_vacuum.atmosphere.speed_of_sound_m_per_s = 0.0;

    bbtc_eb_trajectory_input_double_t in_drag = make_common_input();
    in_drag.origin_position_m.z = 100.0;

    enum { CAP = 2048 };
    bbtc_eb_trajectory_sample_double_t vac_samples[CAP];
    bbtc_eb_trajectory_result_double_t vac_result = {0};
    bbtc_eb_trajectory_sample_double_t drag_samples[CAP];
    bbtc_eb_trajectory_result_double_t drag_result = {0};

    REQUIRE(bbtc_eb_trajectory_run_double(
        &in_vacuum, vac_samples, CAP, &vac_result) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_trajectory_run_double(
        &in_drag, drag_samples, CAP, &drag_result) == BBTC_STATUS_SUCCESS);

    REQUIRE(vac_result.termination == BBTC_EB_TRAJECTORY_GROUND_IMPACT);
    REQUIRE(drag_result.termination == BBTC_EB_TRAJECTORY_GROUND_IMPACT);

    REQUIRE(drag_result.max_height_m < vac_result.max_height_m);
    REQUIRE(drag_result.max_range_m < vac_result.max_range_m);

    /* Mach should decrease over time in drag. */
    REQUIRE(drag_samples[0].mach_number > 0.0);
    REQUIRE(drag_samples[drag_result.sample_count - 1].mach_number
            < drag_samples[0].mach_number);

    return 1;
}


static int test_sample_buffer_full(void)
{
    bbtc_eb_trajectory_input_double_t in = make_common_input();
    in.origin_position_m.z = 100.0;

    enum { CAP = 5 };
    bbtc_eb_trajectory_sample_double_t samples[CAP];
    bbtc_eb_trajectory_result_double_t result = {0};

    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, CAP, &result)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(result.termination == BBTC_EB_TRAJECTORY_SAMPLE_BUFFER_FULL);
    REQUIRE(result.sample_count == CAP);
    return 1;
}


static int test_max_time(void)
{
    bbtc_eb_trajectory_input_double_t in = make_common_input();
    in.origin_position_m.z = 1e6; /* High so we don't hit ground. */
    in.max_time_s = 0.5;

    enum { CAP = 2048 };
    bbtc_eb_trajectory_sample_double_t samples[CAP];
    bbtc_eb_trajectory_result_double_t result = {0};

    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, CAP, &result)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(result.termination == BBTC_EB_TRAJECTORY_MAX_TIME_REACHED);
    REQUIRE(result.flight_time_s >= 0.5);
    REQUIRE(result.flight_time_s < 0.6);
    return 1;
}


static int test_max_distance(void)
{
    bbtc_eb_trajectory_input_double_t in = make_common_input();
    in.origin_position_m.z = 1e6;
    in.max_time_s = 30.0;
    in.max_distance_m = 50.0;

    enum { CAP = 2048 };
    bbtc_eb_trajectory_sample_double_t samples[CAP];
    bbtc_eb_trajectory_result_double_t result = {0};

    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, CAP, &result)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(result.termination == BBTC_EB_TRAJECTORY_MAX_DISTANCE_REACHED);
    REQUIRE(result.max_range_m >= 50.0);
    return 1;
}


static int test_invalid_inputs(void)
{
    bbtc_eb_trajectory_sample_double_t samples[16];
    bbtc_eb_trajectory_result_double_t result = {0};
    bbtc_eb_trajectory_input_double_t in = make_common_input();

    /* Null args. */
    REQUIRE(bbtc_eb_trajectory_run_double(NULL, samples, 16, &result)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, 16, NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(bbtc_eb_trajectory_run_double(&in, NULL, 16, &result)
            == BBTC_STATUS_INVALID_ARGUMENT);

    /* GL is rejected. */
    in.model = BBTC_EB_REFERENCE_DRAG_GL;
    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, 16, &result)
            == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);

    /* Bad form factor. */
    in = make_common_input();
    in.form_factor = -1.0;
    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, 16, &result)
            == BBTC_STATUS_OUTSIDE_DOMAIN);

    /* NaN velocity. */
    in = make_common_input();
    in.muzzle_velocity_m_per_s = NAN;
    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, 16, &result)
            == BBTC_STATUS_NAN_INPUT);

    /* Bad sample interval. */
    in = make_common_input();
    in.sample_interval_s = 0.0;
    REQUIRE(bbtc_eb_trajectory_run_double(&in, samples, 16, &result)
            == BBTC_STATUS_OUTSIDE_DOMAIN);

    return 1;
}


static int test_termination_string(void)
{
    REQUIRE(bbtc_eb_trajectory_termination_string(
        BBTC_EB_TRAJECTORY_GROUND_IMPACT) != NULL);
    REQUIRE(bbtc_eb_trajectory_termination_string(
        (bbtc_eb_trajectory_termination_e)200) != NULL);
    REQUIRE(strstr(bbtc_eb_trajectory_termination_string(
        (bbtc_eb_trajectory_termination_e)200), "unknown") != NULL);

    return 1;
}


int main(void)
{
    if (!test_vacuum_matches_analytic())  return EXIT_FAILURE;
    if (!test_drag_shortens_trajectory()) return EXIT_FAILURE;
    if (!test_sample_buffer_full())       return EXIT_FAILURE;
    if (!test_max_time())                 return EXIT_FAILURE;
    if (!test_max_distance())             return EXIT_FAILURE;
    if (!test_invalid_inputs())           return EXIT_FAILURE;
    if (!test_termination_string())       return EXIT_FAILURE;

    return EXIT_SUCCESS;
}

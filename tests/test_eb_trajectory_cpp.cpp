/**
 * @file
 * @brief Trajectory-1 C++11 consumer verifying C linkage.
 */
#include <bbtc/external_ballistics/trajectory.h>

#include <type_traits>
#include <cstdlib>

using run_double_t = bbtc_status_e (*)(
    const bbtc_eb_trajectory_input_double_t*,
    bbtc_eb_trajectory_sample_double_t*,
    size_t,
    bbtc_eb_trajectory_result_double_t*
);

static_assert(
    std::is_same<
        decltype(&bbtc_eb_trajectory_run_double),
        run_double_t
    >::value,
    "Trajectory-1 run_double signature changed"
);

int main()
{
    bbtc_eb_trajectory_input_double_t in = {};
    in.projectile.principal_inertia.moment_about_x_kg_m2 = 1.0e-4;
    in.projectile.principal_inertia.moment_about_y_kg_m2 = 1.0e-3;
    in.projectile.principal_inertia.moment_about_z_kg_m2 = 1.0e-3;
    in.projectile.mass_kg = 1.0;
    in.projectile.reference_diameter_m = 0.010;
    in.projectile.reference_area_m2 = 7.854e-5;
    in.model = BBTC_EB_REFERENCE_DRAG_G7;
    in.form_factor = 1.0;
    in.muzzle_velocity_m_per_s = 800.0;
    in.launch_elevation_rad = 0.087;
    in.launch_azimuth_rad = 0.0;
    in.origin_position_m = { 0.0, 0.0, 100.0 };
    in.atmosphere.temperature_k = 288.15;
    in.atmosphere.absolute_pressure_pa = 101325.0;
    in.atmosphere.air_density_kg_per_m3 = 1.225;
    in.atmosphere.speed_of_sound_m_per_s = 340.0;
    in.reference_frame.gravitational_acceleration_reference_m_per_s2 =
        { 0.0, 0.0, -9.80665 };
    in.ground_z_m = 0.0;
    in.max_time_s = 30.0;
    in.max_distance_m = 100000.0;
    in.sample_interval_s = 0.05;

    bbtc_eb_trajectory_sample_double_t samples[64];
    bbtc_eb_trajectory_result_double_t result = {};
    const bbtc_status_e s = bbtc_eb_trajectory_run_double(
        &in, samples, 64, &result);
    return s == BBTC_STATUS_SUCCESS ? EXIT_SUCCESS : EXIT_FAILURE;
}

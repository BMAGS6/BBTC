/**
 * @file
 * @brief Verifies BBTC use from an independent CMake consumer project.
 */

#include <bbtc/bbtc.h>

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/**
 * @brief Compares one BBTC diagnostic string against its stable text.
 *
 * @param actual String returned by the BBTC public API.
 * @param expected Stable text required by the public contract.
 *
 * @return `EXIT_SUCCESS` when the strings match; otherwise `EXIT_FAILURE`.
 */
static int
check_string(const char* const actual,
             const char* const expected)
{
    if (actual == NULL)
        return EXIT_FAILURE;

    return strcmp(actual, expected);
}

/**
 * @brief Verifies public precision metadata through the consumer target.
 *
 * @return `EXIT_SUCCESS` when precision metadata is coherent; otherwise
 *         `EXIT_FAILURE`.
 */
static int
check_precision_contract(void)
{
    bbtc_precision_info_t info = {0};

    if (bbtc_precision_info(BBTC_PRECISION_DOUBLE, &info) != BBTC_STATUS_SUCCESS)
        return EXIT_FAILURE;

    if (info.precision     != BBTC_PRECISION_DOUBLE     ||
        info.radix         <  UINT32_C(2)               ||
        info.storage_bytes != (uint32_t)sizeof(double))
    {
        return EXIT_FAILURE;
    }

    return check_string(bbtc_precision_string(BBTC_PRECISION_DOUBLE),
                        "double");
}

/**
 * @brief Verifies the EB0.1-B1 representation through an independent consumer.
 *
 * @details
 * The fixture intentionally performs no external-ballistics arithmetic because
 * EB0.1-B1 introduces representation only. It proves that the umbrella header
 * exposes the native-double vector, quaternion, and rigid-body state records to
 * an ordinary downstream CMake consumer without any Cubes of Honor dependency
 * or manually injected BBTC include path.
 *
 * @return `EXIT_SUCCESS` when nested values retain their assigned meanings;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_state_contract(void)
{
    const bbtc_eb_rigid_body_state_double_t state =
    {
        .orientation_world_from_body =
        {
            .x = 0.0,
            .y = 0.0,
            .z = 0.0,
            .w = 1.0
        },
        .position_m =
        {
            .x = 1.0,
            .y = 2.0,
            .z = 3.0
        },
        .velocity_m_per_s =
        {
            .x = 4.0,
            .y = 5.0,
            .z = 6.0
        },
        .angular_velocity_body_rad_per_s =
        {
            .x = 7.0,
            .y = 8.0,
            .z = 9.0
        },
        .time_s = 10.0
    };

    return bbtc_eb_rigid_body_state_validate_double(&state)
            == BBTC_STATUS_SUCCESS
        && state.orientation_world_from_body.w == 1.0
        && state.position_m.x == 1.0
        && state.velocity_m_per_s.y == 5.0
        && state.angular_velocity_body_rad_per_s.z == 9.0
        && state.time_s == 10.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}

/**
 * @brief Verifies EB0.1-B3 projectile properties through a downstream consumer.
 *
 * @details
 * This independent-consumer check verifies that the public BBTC umbrella
 * exposes the native-double EB projectile-property record and its validator
 * without requiring private include paths or implementation details.
 *
 * @return `EXIT_SUCCESS` when the public records and validator are visible and
 *         usable through `<bbtc/bbtc.h>`; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_projectile_contract(void)
{
    const bbtc_eb_projectile_properties_double_t properties =
    {
        .principal_inertia =
        {
            .moment_about_x_kg_m2 = 1.0,
            .moment_about_y_kg_m2 = 2.0,
            .moment_about_z_kg_m2 = 2.0
        },
        .mass_kg = 1.0,
        .reference_diameter_m = 2.0,
        .reference_area_m2 = 1.0
    };

    return bbtc_eb_projectile_properties_validate_double(&properties)
            == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies EB0.1-B4 local environment samples through a consumer.
 *
 * @details
 * This independent-consumer check proves that `<bbtc/bbtc.h>` exposes the
 * native-double environment record and its public validator without private
 * include paths, environment-provider machinery, or host-specific types.
 *
 * @return `EXIT_SUCCESS` when the public environment contract is usable;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_environment_contract(void)
{
    const bbtc_eb_environment_sample_double_t sample =
    {
        .air_velocity_world_m_per_s =
        {
            .x = -5.0,
            .y = 1.0,
            .z = 0.0
        },
        .temperature_k = 288.15,
        .absolute_pressure_pa = 101325.0,
        .air_density_kg_per_m3 = 1.225,
        .speed_of_sound_m_per_s = 340.29
    };

    return bbtc_eb_environment_sample_validate_double(&sample)
            == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}



/**
 * @brief Verifies EB2.1 relative-air evaluation through a downstream consumer.
 *
 * @details
 * Binary-exact native-double values prove that `<bbtc/bbtc.h>` exposes the new
 * result record and evaluator through the ordinary `bbtc::bbtc` target. The
 * detailed edge/representability matrix remains in the dedicated EB2.1 test.
 *
 * @return `EXIT_SUCCESS` when relative velocity, speed, Mach, and dynamic
 *         pressure are all correct; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_relative_air_contract(void)
{
    const bbtc_eb_vec3_double_t projectile_velocity =
    {
        .x = 3.0,
        .y = 4.0,
        .z = 0.0
    };

    const bbtc_eb_environment_sample_double_t environment =
    {
        .air_velocity_world_m_per_s = {0},
        .temperature_k = 1.0,
        .absolute_pressure_pa = 0.0,
        .air_density_kg_per_m3 = 2.0,
        .speed_of_sound_m_per_s = 5.0
    };

    bbtc_eb_relative_air_double_t relative_air = {0};

    return bbtc_eb_relative_air_evaluate_double(
               &projectile_velocity,
               &environment,
               &relative_air
           ) == BBTC_STATUS_SUCCESS
            && relative_air
                   .projectile_relative_to_air_velocity_world_m_per_s.x == 3.0
            && relative_air
                   .projectile_relative_to_air_velocity_world_m_per_s.y == 4.0
            && relative_air.projectile_relative_to_air_speed_m_per_s == 5.0
            && relative_air.mach_number == 1.0
            && relative_air.dynamic_pressure_pa == 25.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies EB3.1 body-frame relative-air transformation downstream.
 *
 * @details
 * A binary-exact 180-degree rotation about body +X proves that
 * `<bbtc/bbtc.h>` exposes the EB3.1 evaluator, that the static-library symbol
 * links for an independent consumer, and that world/reference-to-body
 * transformation semantics are usable without any private BBTC header.
 *
 * @return `EXIT_SUCCESS` when the exact expected body-frame vector is
 *         produced; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_body_relative_air_contract(void)
{
    const bbtc_eb_quat_double_t orientation_world_from_body =
    {
        .x = 1.0,
        .y = 0.0,
        .z = 0.0,
        .w = 0.0
    };

    const bbtc_eb_vec3_double_t relative_air_world =
    {
        .x = 1.0,
        .y = 2.0,
        .z = 3.0
    };

    bbtc_eb_vec3_double_t relative_air_body = {0};

    return bbtc_eb_body_relative_air_evaluate_double(
               &orientation_world_from_body,
               &relative_air_world,
               &relative_air_body
           ) == BBTC_STATUS_SUCCESS
            && relative_air_body.x == 1.0
            && relative_air_body.y == -2.0
            && relative_air_body.z == -3.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies EB3.2 aerodynamic-angle evaluation downstream.
 *
 * @details
 * A body-frame vector with positive forward, rightward, and downward
 * projectile-relative-air components proves that `<bbtc/bbtc.h>` exposes the
 * EB3.2 result type and evaluator, that the static-library symbol links for an
 * independent consumer, and that both conventional aerodynamic angles are
 * produced without access to BBTC private implementation headers.
 *
 * Exact transcendental values are intentionally not duplicated here; the
 * dedicated EB3.2 numerical tests own that responsibility. This consumer
 * fixture verifies the public integration boundary.
 *
 * @return `EXIT_SUCCESS` when both expected positive angles are finite and
 *         physically bounded; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_aerodynamic_angles_contract(void)
{
    const bbtc_eb_vec3_double_t relative_air_body =
    {
        .x = 1.0,
        .y = 1.0,
        .z = 1.0
    };

    bbtc_eb_aerodynamic_angles_double_t angles = {0};

    return bbtc_eb_aerodynamic_angles_evaluate_double(
               &relative_air_body,
               &angles
           ) == BBTC_STATUS_SUCCESS
            && angles.angle_of_attack_rad > 0.0
            && angles.angle_of_attack_rad < 2.0
            && angles.sideslip_angle_rad > 0.0
            && angles.sideslip_angle_rad < 2.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies EB3.3 basic aerodynamic coefficients downstream.
 *
 * @details
 * This deliberately simple exact-forward case verifies that the installed
 * public umbrella exposes the EB3.3 configuration/result records, validator,
 * evaluator, applicability metadata, and static-library symbols to a completely
 * independent CMake consumer.
 *
 * Detailed finite-angle numerical behavior belongs to the dedicated EB3.3
 * test. The consumer fixture checks the public integration boundary.
 *
 * @return `EXIT_SUCCESS` when the exact forward coefficient result and metadata
 *         are visible and correct; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_basic_aerodynamic_model_contract(void)
{
    const bbtc_eb_basic_aerodynamic_model_double_t model =
    {
        .zero_incidence_axial_force_coefficient = -0.25,
        .backward_minus_forward_axial_force_coefficient = -0.75,
        .transverse_force_slope_per_rad = 2.0,
        .transverse_moment_slope_per_rad = -0.5,
        .minimum_calibrated_mach = 0.5,
        .maximum_calibrated_mach = 3.0,
        .maximum_calibrated_incidence_rad = 1.0
    };

    const bbtc_eb_aerodynamic_angles_double_t angles = {0};
    bbtc_eb_basic_aerodynamic_result_double_t result = {0};

    return bbtc_eb_basic_aerodynamic_model_validate_double(&model)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_basic_aerodynamic_model_evaluate_double(
                1.0,
                &angles,
                &model,
                &result
            ) == BBTC_STATUS_SUCCESS
            && result.coefficients.force_x_coefficient == -0.25
            && result.coefficients.force_y_coefficient == 0.0
            && result.coefficients.force_z_coefficient == 0.0
            && result.coefficients.roll_moment_coefficient == 0.0
            && result.coefficients.pitch_moment_coefficient == 0.0
            && result.coefficients.yaw_moment_coefficient == 0.0
            && result.applicability_flags
                == BBTC_APPLICABILITY_NONE_REPORTED
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies EB3.4 dimensional aerodynamic loads downstream.
 *
 * @details
 * Identity orientation and binary-exact values verify that the independent
 * consumer can see and link the EB3.4 public evaluator through
 * `<bbtc/bbtc.h>`. Detailed range, diagnostic, and rotation edge behavior
 * remains owned by the dedicated EB3.4 contract test.
 *
 * @return `EXIT_SUCCESS` when force and moment dimensionalization are exact;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_aerodynamic_force_moment_contract(void)
{
    const bbtc_eb_quat_double_t orientation = {.w = 1.0};

    const bbtc_eb_aerodynamic_coefficients_double_t coefficients =
    {
        .force_x_coefficient = 1.0,
        .force_y_coefficient = -2.0,
        .force_z_coefficient = 0.5,
        .roll_moment_coefficient = 0.25,
        .pitch_moment_coefficient = -0.5,
        .yaw_moment_coefficient = 1.0
    };

    bbtc_eb_force_moment_double_t force_moment = {0};

    return bbtc_eb_aerodynamic_force_moment_evaluate_double(
               2.0,
               3.0,
               4.0,
               &orientation,
               &coefficients,
               &force_moment
           ) == BBTC_STATUS_SUCCESS
            && force_moment.applied_force_reference_n.x == 6.0
            && force_moment.applied_force_reference_n.y == -12.0
            && force_moment.applied_force_reference_n.z == 3.0
            && force_moment.applied_moment_body_n_m.x == 6.0
            && force_moment.applied_moment_body_n_m.y == -12.0
            && force_moment.applied_moment_body_n_m.z == 24.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies EB2.2 constant drag through the independent consumer.
 *
 * Binary-exact values verify umbrella-header visibility, static-library
 * linkage, the native-double model, the frozen evaluator signature, force
 * direction, drag magnitude, and exact-zero aerodynamic moment.
 *
 * @return `EXIT_SUCCESS` when the expected B8 drag load is produced;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_constant_drag_contract(void)
{
    const bbtc_eb_constant_drag_model_double_t model =
    {
        .drag_coefficient = 0.5
    };

    const bbtc_eb_relative_air_double_t relative_air =
    {
        .projectile_relative_to_air_velocity_world_m_per_s =
        {
            .x = 3.0,
            .y = 4.0,
            .z = 0.0
        },
        .projectile_relative_to_air_speed_m_per_s = 5.0,
        .mach_number = 1.0,
        .dynamic_pressure_pa = 10.0
    };

    bbtc_eb_force_moment_double_t force_moment = {0};

    return bbtc_eb_constant_drag_evaluate_double(
               2.0,
               &model,
               &relative_air,
               &force_moment
           ) == BBTC_STATUS_SUCCESS
            && force_moment.applied_force_reference_n.x == -6.0
            && force_moment.applied_force_reference_n.y == -8.0
            && force_moment.applied_force_reference_n.z == 0.0
            && force_moment.applied_moment_body_n_m.x == 0.0
            && force_moment.applied_moment_body_n_m.y == 0.0
            && force_moment.applied_moment_body_n_m.z == 0.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Native-double environment callback for the independent consumer.
 */
static bbtc_status_e
consumer_environment_provider(
    const void* context,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_environment_sample_double_t* out_sample
)
{
    (void)context;

    *out_sample = (bbtc_eb_environment_sample_double_t)
    {
        .air_velocity_world_m_per_s =
        {
            .x = position_world_m->x + time_s,
            .y = position_world_m->y,
            .z = position_world_m->z
        },
        .temperature_k = 288.15,
        .absolute_pressure_pa = 101325.0,
        .air_density_kg_per_m3 = 1.225,
        .speed_of_sound_m_per_s = 340.29
    };

    return BBTC_STATUS_SUCCESS;
}

/**
 * @brief Verifies EB0.1-B5 provider dispatch through a downstream consumer.
 *
 * @return `EXIT_SUCCESS` when the callback descriptor and dispatch function are
 *         usable solely through `<bbtc/bbtc.h>`; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_environment_provider_contract(void)
{
    const bbtc_eb_environment_provider_double_t provider =
    {
        .sample = consumer_environment_provider,
        .context = NULL
    };
    const bbtc_eb_vec3_double_t position = {.x = 10.0, .y = 20.0, .z = 30.0};
    bbtc_eb_environment_sample_double_t sample = {0};

    return bbtc_eb_environment_provider_sample_double(
               &provider,
               &position,
               2.0,
               &sample
           ) == BBTC_STATUS_SUCCESS
            && sample.air_velocity_world_m_per_s.x == 12.0
            && sample.air_velocity_world_m_per_s.y == 20.0
            && sample.air_velocity_world_m_per_s.z == 30.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}

/**
 * @brief Verifies EB0.1-B6 reference-frame samples through a downstream consumer.
 *
 * @return `EXIT_SUCCESS` when the native-double sample and validator are usable
 *         solely through `<bbtc/bbtc.h>`; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_reference_frame_contract(void)
{
    const bbtc_eb_reference_frame_sample_double_t sample =
    {
        .gravitational_acceleration_reference_m_per_s2 =
        {
            .x = 0.0,
            .y = 0.0,
            .z = 9.81
        },
        .reference_frame_origin_acceleration_reference_m_per_s2 =
        {
            .x = -0.02,
            .y = 0.0,
            .z = 0.01
        },
        .reference_frame_angular_velocity_reference_rad_per_s =
        {
            .x = 0.0,
            .y = 7.292115e-5,
            .z = 0.0
        },
        .reference_frame_angular_acceleration_reference_rad_per_s2 =
        {
            .x = 0.0,
            .y = 0.0,
            .z = 0.0
        }
    };

    return bbtc_eb_reference_frame_sample_validate_double(&sample)
            == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Native-double B7 callback for the independent consumer fixture.
 *
 * The sample is intentionally derived only from explicit position/time inputs
 * so this consumer exercises the public B7 callback and dispatch boundary
 * without relying on private BBTC headers or host-specific state.
 */
static bbtc_status_e
consumer_reference_frame_provider(
    const void* context,
    const bbtc_eb_vec3_double_t* position_reference_m,
    double time_s,
    bbtc_eb_reference_frame_sample_double_t* out_sample
)
{
    (void)context;

    *out_sample = (bbtc_eb_reference_frame_sample_double_t){0};

    out_sample->gravitational_acceleration_reference_m_per_s2.x =
        position_reference_m->x + time_s;
    out_sample->gravitational_acceleration_reference_m_per_s2.z = 9.81;
    out_sample->reference_frame_origin_acceleration_reference_m_per_s2.y =
        position_reference_m->y;
    out_sample->reference_frame_angular_velocity_reference_rad_per_s.z =
        time_s;

    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Verifies EB0.1-B7 dispatch through an independent downstream consumer.
 *
 * @return `EXIT_SUCCESS` when the callback descriptor and dispatch function are
 *         usable solely through `<bbtc/bbtc.h>`; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_reference_frame_provider_contract(void)
{
    const bbtc_eb_reference_frame_provider_double_t provider =
    {
        .sample = consumer_reference_frame_provider,
        .context = NULL
    };
    const bbtc_eb_vec3_double_t position =
    {
        .x = 10.0,
        .y = 20.0,
        .z = 30.0
    };
    bbtc_eb_reference_frame_sample_double_t sample = {0};

    return bbtc_eb_reference_frame_provider_sample_double(
               &provider,
               &position,
               2.0,
               &sample
           ) == BBTC_STATUS_SUCCESS
            && sample.gravitational_acceleration_reference_m_per_s2.x == 12.0
            && sample.gravitational_acceleration_reference_m_per_s2.z == 9.81
            && sample
                   .reference_frame_origin_acceleration_reference_m_per_s2.y
                == 20.0
            && sample.reference_frame_angular_velocity_reference_rad_per_s.z
                == 2.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}



/**
 * @brief Verifies EB0.1-B8 force/moment values through a downstream consumer.
 *
 * @details
 * This independent-consumer check proves that `<bbtc/bbtc.h>` exposes the
 * native-double B8 record and validator without private headers, equations of
 * motion, or host-specific vector types.
 *
 * @return `EXIT_SUCCESS` when the public B8 value boundary is usable;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_force_moment_contract(void)
{
    const bbtc_eb_force_moment_double_t force_moment =
    {
        .applied_force_reference_n =
        {
            .x = -125.0,
            .y = 4.5,
            .z = 0.25
        },
        .applied_moment_body_n_m =
        {
            .x = 0.001,
            .y = -7.0,
            .z = 42.0
        }
    };

    return bbtc_eb_force_moment_validate_double(&force_moment)
            == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies EB0.1-B9 state derivatives through a downstream consumer.
 *
 * @details
 * This independent-consumer check proves that `<bbtc/bbtc.h>` exposes the
 * native-double derivative record and validator without private headers,
 * equations of motion, or numerical-integration machinery.
 *
 * @return `EXIT_SUCCESS` when the public B9 derivative boundary is usable;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_state_derivative_contract(void)
{
    const bbtc_eb_rigid_body_state_derivative_double_t derivative =
    {
        .orientation_world_from_body_derivative_per_s =
        {
            .x = 2.0,
            .y = -3.0,
            .z = 4.0,
            .w = -5.0
        },
        .position_derivative_reference_m_per_s =
        {
            .x = 700.0,
            .y = -2.0,
            .z = 1.0
        },
        .velocity_derivative_reference_m_per_s2 =
        {
            .x = -9.0,
            .y = 8.0,
            .z = -7.0
        },
        .angular_velocity_derivative_body_rad_per_s2 =
        {
            .x = 6.0,
            .y = -5.0,
            .z = 4.0
        }
    };

    return bbtc_eb_rigid_body_state_derivative_validate_double(&derivative)
            == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}
static bbtc_status_e
consumer_state_derivative_provider(
    const void* context,
    const bbtc_eb_rigid_body_state_double_t* state,
    bbtc_eb_rigid_body_state_derivative_double_t* out_derivative
)
{
    (void)context;
    out_derivative->position_derivative_reference_m_per_s =
        state->velocity_m_per_s;
    out_derivative->velocity_derivative_reference_m_per_s2.z = -9.81;
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Verifies EB0.1-B10 derivative-provider dispatch downstream.
 *
 * @return `EXIT_SUCCESS` when the B10 public provider boundary is usable;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_state_derivative_provider_contract(void)
{
    const bbtc_eb_state_derivative_provider_double_t provider =
    {
        .evaluate = consumer_state_derivative_provider,
        .context = NULL
    };
    const bbtc_eb_rigid_body_state_double_t state =
    {
        .orientation_world_from_body = {.w = 1.0},
        .position_m = {.x = 10.0, .y = 20.0, .z = 30.0},
        .velocity_m_per_s = {.x = 700.0, .y = -2.0, .z = 1.0},
        .angular_velocity_body_rad_per_s = {.x = 100.0},
        .time_s = 2.0
    };
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    return bbtc_eb_state_derivative_provider_evaluate_double(
               &provider, &state, &derivative
           ) == BBTC_STATUS_SUCCESS
            && derivative.position_derivative_reference_m_per_s.x == 700.0
            && derivative.velocity_derivative_reference_m_per_s2.z == -9.81
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static bbtc_status_e
consumer_zero_state_derivative_provider(
    const void* context,
    const bbtc_eb_rigid_body_state_double_t* state,
    bbtc_eb_rigid_body_state_derivative_double_t* out_derivative
)
{
    (void)context;
    (void)state;
    (void)out_derivative;
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Verifies EB0.1-B11 RK4 stepping through the downstream umbrella API.
 *
 * @return `EXIT_SUCCESS` when one synthetic native-double RK4 step succeeds;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_integrator_contract(void)
{
    const bbtc_eb_state_derivative_provider_double_t provider =
    {
        .evaluate = consumer_zero_state_derivative_provider,
        .context = NULL
    };

    bbtc_eb_rigid_body_state_double_t state =
    {
        .orientation_world_from_body = {.w = 1.0},
        .position_m = {.x = 12.0, .y = -3.0, .z = 8.0},
        .velocity_m_per_s = {.x = 700.0},
        .time_s = 2.0
    };

    return bbtc_eb_rk4_step_double(&provider, 0.25, &state)
            == BBTC_STATUS_SUCCESS
            && state.time_s == 2.25
            && state.position_m.x == 12.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}




/**
 * @brief Verifies EB1.1 inertial-vacuum derivative evaluation downstream.
 *
 * @details
 * This independent-consumer case uses only `<bbtc/bbtc.h>` and the linked
 * `bbtc::bbtc` target. Binary-exact inputs verify public API visibility,
 * linkage, translational force/mass plus gravity, quaternion kinematics, and
 * principal-axis torque response without private headers.
 *
 * @return `EXIT_SUCCESS` when one native-double EB1.1 derivative is correct;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_inertial_vacuum_contract(void)
{
    const bbtc_eb_rigid_body_state_double_t state =
    {
        .orientation_world_from_body = {.w = 1.0},
        .velocity_m_per_s = {.x = 10.0},
        .angular_velocity_body_rad_per_s = {.x = 2.0},
        .time_s = 0.0
    };

    const bbtc_eb_projectile_properties_double_t projectile =
    {
        .principal_inertia =
        {
            .moment_about_x_kg_m2 = 3.0,
            .moment_about_y_kg_m2 = 3.0,
            .moment_about_z_kg_m2 = 3.0
        },
        .mass_kg = 2.0,
        .reference_diameter_m = 1.0,
        .reference_area_m2 = 1.0
    };

    const bbtc_eb_reference_frame_sample_double_t reference_frame =
    {
        .gravitational_acceleration_reference_m_per_s2 = {.z = -9.0}
    };

    const bbtc_eb_force_moment_double_t force_moment =
    {
        .applied_force_reference_n = {.x = 4.0},
        .applied_moment_body_n_m = {.x = 6.0}
    };

    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    return bbtc_eb_inertial_vacuum_derivative_evaluate_double(
               &state,
               &projectile,
               &reference_frame,
               &force_moment,
               &derivative
           ) == BBTC_STATUS_SUCCESS
            && derivative.position_derivative_reference_m_per_s.x == 10.0
            && derivative.velocity_derivative_reference_m_per_s2.x == 2.0
            && derivative.velocity_derivative_reference_m_per_s2.z == -9.0
            && derivative.orientation_world_from_body_derivative_per_s.x == 1.0
            && derivative.angular_velocity_derivative_body_rad_per_s2.x == 2.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}



static bbtc_status_e
consumer_inertial_vacuum_frame_provider(
    const void* context,
    const bbtc_eb_vec3_double_t* position_reference_m,
    double time_s,
    bbtc_eb_reference_frame_sample_double_t* out_sample
)
{
    (void)context;
    (void)position_reference_m;
    (void)time_s;

    *out_sample = (bbtc_eb_reference_frame_sample_double_t)
    {
        .gravitational_acceleration_reference_m_per_s2 = {.z = -8.0}
    };
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Verifies EB1.2 provider binding through the downstream public API.
 *
 * @return `EXIT_SUCCESS` when one bound native-double derivative is correct;
 *         otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_inertial_vacuum_provider_contract(void)
{
    const bbtc_eb_inertial_vacuum_provider_config_double_t config =
    {
        .projectile =
        {
            .principal_inertia =
            {
                .moment_about_x_kg_m2 = 3.0,
                .moment_about_y_kg_m2 = 3.0,
                .moment_about_z_kg_m2 = 3.0
            },
            .mass_kg = 2.0,
            .reference_diameter_m = 1.0,
            .reference_area_m2 = 1.0
        },
        .constant_force_moment =
        {
            .applied_force_reference_n = {.x = 4.0}
        },
        .reference_frame_provider =
        {
            .sample = consumer_inertial_vacuum_frame_provider,
            .context = NULL
        }
    };

    const bbtc_eb_rigid_body_state_double_t state =
    {
        .orientation_world_from_body = {.w = 1.0},
        .velocity_m_per_s = {.x = 10.0},
        .time_s = 0.0
    };

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    return bbtc_eb_inertial_vacuum_provider_config_validate_double(&config)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_inertial_vacuum_provider_bind_double(
                &config,
                &provider
            ) == BBTC_STATUS_SUCCESS
            && provider.context == &config
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_SUCCESS
            && derivative.position_derivative_reference_m_per_s.x == 10.0
            && derivative.velocity_derivative_reference_m_per_s2.x == 2.0
            && derivative.velocity_derivative_reference_m_per_s2.z == -8.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Inertial B7 callback for the EB2.3 independent-consumer fixture.
 */
static bbtc_status_e
consumer_inertial_drag_frame_provider(
    const void* context,
    const bbtc_eb_vec3_double_t* position_reference_m,
    double time_s,
    bbtc_eb_reference_frame_sample_double_t* out_sample
)
{
    (void)context;
    (void)position_reference_m;
    (void)time_s;

    *out_sample = (bbtc_eb_reference_frame_sample_double_t){0};
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Stationary-air B5 callback for the EB2.3 independent consumer.
 */
static bbtc_status_e
consumer_inertial_drag_environment_provider(
    const void* context,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_environment_sample_double_t* out_sample
)
{
    (void)context;
    (void)position_world_m;
    (void)time_s;

    *out_sample = (bbtc_eb_environment_sample_double_t)
    {
        .temperature_k = 1.0,
        .air_density_kg_per_m3 = 2.0,
        .speed_of_sound_m_per_s = 5.0
    };
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Verifies EB2.3 composition through an independent downstream consumer.
 *
 * @return `EXIT_SUCCESS` when one bound native-double derivative includes the
 *         expected constant load plus constant-coefficient drag.
 */
static int
check_external_ballistics_inertial_constant_drag_provider_contract(void)
{
    const bbtc_eb_inertial_constant_drag_provider_config_double_t config =
    {
        .projectile =
        {
            .principal_inertia =
            {
                .moment_about_x_kg_m2 = 3.0,
                .moment_about_y_kg_m2 = 3.0,
                .moment_about_z_kg_m2 = 3.0
            },
            .mass_kg = 2.0,
            .reference_diameter_m = 1.0,
            .reference_area_m2 = 2.0
        },
        .constant_force_moment =
        {
            .applied_force_reference_n = {.x = 4.0}
        },
        .reference_frame_provider =
        {
            .sample = consumer_inertial_drag_frame_provider,
            .context = NULL
        },
        .environment_provider =
        {
            .sample = consumer_inertial_drag_environment_provider,
            .context = NULL
        },
        .drag_model =
        {
            .drag_coefficient = 0.5
        }
    };

    const bbtc_eb_rigid_body_state_double_t state =
    {
        .orientation_world_from_body = {.w = 1.0},
        .velocity_m_per_s = {.x = 3.0, .y = 4.0},
        .time_s = 0.0
    };

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    return bbtc_eb_inertial_constant_drag_provider_config_validate_double(
               &config
           ) == BBTC_STATUS_SUCCESS
            && bbtc_eb_inertial_constant_drag_provider_bind_double(
                &config,
                &provider
            ) == BBTC_STATUS_SUCCESS
            && provider.context == &config
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_SUCCESS
            && derivative.position_derivative_reference_m_per_s.x == 3.0
            && derivative.position_derivative_reference_m_per_s.y == 4.0
            && derivative.velocity_derivative_reference_m_per_s2.x == -5.5
            && derivative.velocity_derivative_reference_m_per_s2.y == -10.0
            && derivative.velocity_derivative_reference_m_per_s2.z == 0.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}

/**
 * @brief Verifies precision-qualified geometry through the consumer target.
 *
 * @return `EXIT_SUCCESS` when the geometry contract works; otherwise
 *         `EXIT_FAILURE`.
 */
static uint8_t
check_geometry_contract(void)
{
    const bbtc_ib_geometry_double_t geometry =
    {
        .initial_behind_projectile_volume_m3 = 4.0e-6,
        .bore_cross_sectional_area_m2        = 5.0e-5,
        .projectile_effective_base_area_m2   = 4.8e-5,
        .projectile_travel_to_muzzle_m       = 0.6
    };

    return bbtc_ib_geometry_validate_double(&geometry) == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies precision-qualified projectile data through the consumer.
 *
 * @return `EXIT_SUCCESS` when the projectile contract works; otherwise
 *         `EXIT_FAILURE`.
 */
static int
check_projectile_contract(void)
{
    const bbtc_ib_projectile_double_t projectile =
    {
        .mass_kg = 0.01134
    };

    return bbtc_ib_projectile_validate_double(&projectile) == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies precision-qualified propellant-charge data through the consumer.
 *
 * @return `EXIT_SUCCESS` when the propellant-charge contract works; otherwise
 *         `EXIT_FAILURE`.
 */
static int
check_propellant_charge_contract(void)
{
    const bbtc_ib_propellant_charge_double_t charge =
    {
        .charge_mass_kg                    = 0.0030,
        .condensed_phase_density_kg_per_m3 = 1600.0
    };

    return bbtc_ib_propellant_charge_validate_double(&charge) == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}

/**
 * @brief Verifies composed loading-state evaluation through the consumer.
 *
 * @return `EXIT_SUCCESS` when composition and derived volumes work; otherwise
 *         `EXIT_FAILURE`.
 */
static int
check_loading_state_contract(void)
{
    const bbtc_ib_loading_state_double_t loading_state =
    {
        .geometry =
        {
            .initial_behind_projectile_volume_m3 = 8.0,
            .bore_cross_sectional_area_m2        = 1.0,
            .projectile_effective_base_area_m2   = 1.0,
            .projectile_travel_to_muzzle_m       = 1.0
        },

        .projectile =
        {
            .mass_kg = 1.0
        },

        .propellant_charge =
        {
            .charge_mass_kg                    = 6.0,
            .condensed_phase_density_kg_per_m3 = 2.0
        }
    };

    bbtc_ib_loading_state_volumes_double_t volumes = {0};

    if (bbtc_ib_loading_state_evaluate_double(&loading_state, &volumes)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return volumes.condensed_propellant_volume_m3 == 3.0
        && volumes.initial_free_gas_volume_m3 == 5.0
            ? EXIT_SUCCESS
            : EXIT_FAILURE;
}


/**
 * @brief Verifies initial gas-state validation through the consumer.
 *
 * @return `EXIT_SUCCESS` when the initial gas-state contract works; otherwise
 *         `EXIT_FAILURE`.
 */
static int
check_initial_gas_state_contract(void)
{
    const bbtc_ib_initial_gas_state_double_t state =
    {
        .absolute_pressure_pa = 101325.0,
        .temperature_k        = 293.15
    };

    return bbtc_ib_initial_gas_state_validate_double(&state) == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies the initial propellant-condition API through an independent
 *        CMake consumer.
 */
static int
check_initial_propellant_condition_contract(void)
{
    const bbtc_ib_initial_propellant_condition_double_t condition =
    {
        .temperature_k = 293.15
    };

    return bbtc_ib_initial_propellant_condition_validate_double(&condition)
            == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies Noble-Abel gas-model validation through the consumer.
 *
 * @return `EXIT_SUCCESS` when the gas-model contract works; otherwise
 *         `EXIT_FAILURE`.
 */
static int
check_noble_abel_gas_model_contract(void)
{
    const bbtc_ib_noble_abel_gas_model_double_t model =
    {
        .specific_gas_constant_j_per_kg_k          = 287.0,
        .constant_volume_specific_heat_j_per_kg_k  = 718.0,
        .covolume_m3_per_kg                        = 0.001
    };

    return bbtc_ib_noble_abel_gas_model_validate_double(&model)
            == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Verifies first-order virial validation and evaluation through the
 *        independent consumer target.
 *
 * @return `EXIT_SUCCESS` when the public virial contract works; otherwise
 *         `EXIT_FAILURE`.
 */
static int
check_first_order_virial_gas_model_contract(void)
{
    const double coefficients[] ={0.0};

    const bbtc_ib_first_order_virial_gas_model_double_t model =
    {
        .specific_gas_constant_j_per_kg_k                   = 287.0,
        .ideal_gas_constant_volume_specific_heat_j_per_kg_k = 718.0,
        .minimum_calibrated_density_kg_per_m3               = 0.0,
        .maximum_calibrated_density_kg_per_m3               = 500.0,
        .second_density_virial_coefficient_law =
        {
            .minimum_temperature_k = 250.0,
            .maximum_temperature_k = 4000.0,
            .second_density_virial_chebyshev_coefficients_m3_per_kg =
                coefficients,
            .coefficient_count = 1u
        }
    };

    bbtc_ib_first_order_virial_temperature_terms_double_t terms = {0};

    if (bbtc_ib_first_order_virial_gas_model_validate_double(&model)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_ib_first_order_virial_temperature_law_evaluate_double(&model.second_density_virial_coefficient_law,
                                                                   1000.0,
                                                                   &terms)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return terms.second_density_virial_coefficient_m3_per_kg == 0.0 &&
           terms.first_temperature_derivative_m3_per_kg_k    == 0.0 &&
           terms.second_temperature_derivative_m3_per_kg_k2  == 0.0
                ? EXIT_SUCCESS
                : EXIT_FAILURE;
}




/**
 * @brief Verifies initial free-gas closure through the independent consumer.
 *
 * @details
 * Both concrete reduced-gas backends are reduced to the same exact ideal-gas
 * state. This deliberately tests public-header visibility, static-library
 * linkage (including the transitive math-library dependency), solution-record
 * semantics, applicability metadata, and the new IB0.3j entry points. Detailed
 * nonideal and numerical-edge behavior remains in the dedicated closure test.
 *
 * @return `EXIT_SUCCESS` when both public closure APIs recover the exact
 *         expected density and gas mass; otherwise `EXIT_FAILURE`.
 */
static int
check_initial_gas_closure_contract(void)
{
    const double virial_coefficients[] ={0.0};

    const bbtc_ib_initial_gas_state_double_t initial_gas_state =
    {
        .absolute_pressure_pa = 600.0,
        .temperature_k        = 3.0
    };

    const bbtc_ib_noble_abel_gas_model_double_t noble_abel_model =
    {
        .specific_gas_constant_j_per_kg_k         = 100.0,
        .constant_volume_specific_heat_j_per_kg_k = 500.0,
        .covolume_m3_per_kg                       = 0.0
    };

    const bbtc_ib_first_order_virial_gas_model_double_t virial_model =
    {
        .specific_gas_constant_j_per_kg_k                   = 100.0,
        .ideal_gas_constant_volume_specific_heat_j_per_kg_k = 500.0,
        .minimum_calibrated_density_kg_per_m3               = 0.0,
        .maximum_calibrated_density_kg_per_m3               = 5.0,
        .second_density_virial_coefficient_law =
        {
            .minimum_temperature_k = 1.0,
            .maximum_temperature_k = 5.0,
            .second_density_virial_chebyshev_coefficients_m3_per_kg =
                virial_coefficients,
            .coefficient_count = 1u
        }
    };

    bbtc_ib_initial_gas_solution_double_t noble_abel_solution = {0};
    bbtc_ib_initial_gas_solution_double_t virial_solution     = {0};

    if (bbtc_ib_noble_abel_initial_gas_solve_double(&noble_abel_model,
                                                    &initial_gas_state,
                                                    0.25,
                                                    &noble_abel_solution)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_ib_first_order_virial_initial_gas_solve_double(&virial_model,
                                                            &initial_gas_state,
                                                            0.25,
                                                            &virial_solution)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (noble_abel_solution.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED
        ||
        virial_solution.applicability_flags     != BBTC_APPLICABILITY_NONE_REPORTED)
    {
        return EXIT_FAILURE;
    }

    if (noble_abel_solution.density_kg_per_m3 != 2.0  ||
        noble_abel_solution.gas_mass_kg       != 0.5  ||
        virial_solution.density_kg_per_m3     != 2.0  ||
        virial_solution.gas_mass_kg           != 0.5)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verifies the reduced-gas thermodynamic evaluators through the
 *        independent CMake consumer.
 *
 * @details
 * This deliberately exercises both concrete reduced-gas backends through the
 * public umbrella header. The parameter choices reduce both models to the same
 * exact ideal-gas state so that the consumer test verifies linkage, record
 * visibility, caloric-reference semantics, common result layout, and the
 * concrete evaluator entry points without introducing calibration data.
 *
 * @return `EXIT_SUCCESS` when both public thermodynamic evaluators produce the
 *         expected state; otherwise `EXIT_FAILURE`.
 */
static int
check_reduced_gas_thermodynamics_contract(void)
{
    const double virial_coefficients[] = {0.0};

    const bbtc_ib_caloric_reference_double_t caloric_reference =
    {
        .reference_temperature_k                     = 300.0,
        .reference_specific_internal_energy_j_per_kg = 1000.0
    };

    const bbtc_ib_noble_abel_gas_model_double_t noble_abel_model =
    {
        .specific_gas_constant_j_per_kg_k         = 100.0,
        .constant_volume_specific_heat_j_per_kg_k = 500.0,
        .covolume_m3_per_kg                       = 0.0
    };

    const bbtc_ib_first_order_virial_gas_model_double_t virial_model =
    {
        .specific_gas_constant_j_per_kg_k                   = 100.0,
        .ideal_gas_constant_volume_specific_heat_j_per_kg_k = 500.0,
        .minimum_calibrated_density_kg_per_m3               = 0.0,
        .maximum_calibrated_density_kg_per_m3               = 5.0,
        .second_density_virial_coefficient_law =
        {
            .minimum_temperature_k = 200.0,
            .maximum_temperature_k = 400.0,
            .second_density_virial_chebyshev_coefficients_m3_per_kg =
                virial_coefficients,
            .coefficient_count = 1U
        }
    };

    bbtc_ib_reduced_gas_thermodynamic_result_double_t noble_abel_result = {0};
    bbtc_ib_reduced_gas_thermodynamic_result_double_t virial_result     = {0};

    if (bbtc_ib_caloric_reference_validate_double(&caloric_reference)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_ib_noble_abel_thermodynamics_evaluate_double(&noble_abel_model,
                                                          2.0,
                                                          300.0,
                                                          &caloric_reference,
                                                          &noble_abel_result)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_ib_first_order_virial_thermodynamics_evaluate_double(&virial_model,
                                                                  2.0,
                                                                  300.0,
                                                                  &caloric_reference,
                                                                  &virial_result)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (noble_abel_result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED
        ||
        virial_result.applicability_flags     != BBTC_APPLICABILITY_NONE_REPORTED)
    {
        return EXIT_FAILURE;
    }

    if (noble_abel_result.pressure_pa                                 != 60000.0
        || noble_abel_result.specific_internal_energy_j_per_kg        != 1000.0
        || noble_abel_result.constant_volume_specific_heat_j_per_kg_k != 500.0
        || noble_abel_result.pressure_density_derivative_at_constant_temperature_pa_m3_per_kg
            != 30000.0
        || noble_abel_result.pressure_temperature_derivative_at_constant_density_pa_per_k
            != 200.0)
    {
        return EXIT_FAILURE;
    }

    if (virial_result.pressure_pa != noble_abel_result.pressure_pa
        ||
        virial_result.specific_internal_energy_j_per_kg
            != noble_abel_result.specific_internal_energy_j_per_kg
        ||
        virial_result.constant_volume_specific_heat_j_per_kg_k
            != noble_abel_result.constant_volume_specific_heat_j_per_kg_k
        ||
        virial_result.pressure_density_derivative_at_constant_temperature_pa_m3_per_kg
            != noble_abel_result.pressure_density_derivative_at_constant_temperature_pa_m3_per_kg
        ||
        virial_result.pressure_temperature_derivative_at_constant_density_pa_per_k
            != noble_abel_result.pressure_temperature_derivative_at_constant_density_pa_per_k)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

/**
 * @brief Verifies canonical propellant-grain regression through the consumer.
 *
 * @details
 * The binary-exact rectangular-prism case verifies public umbrella-header
 * visibility, static-library linkage, geometry validation, common grain-state
 * semantics, and the native-double evaluator without tolerance noise. Detailed
 * geometry families and boundary behavior remain in the dedicated IB0.4b test.
 *
 * @return `EXIT_SUCCESS` when the public grain-regression API produces the
 *         exact expected state; otherwise `EXIT_FAILURE`.
 */
static int
check_propellant_grain_geometry_contract(void)
{
    const bbtc_ib_rectangular_prismatic_grain_geometry_double_t geometry =
    {
        .initial_length_m    = 4.0,
        .initial_width_m     = 4.0,
        .initial_thickness_m = 4.0
    };

    bbtc_ib_propellant_grain_state_double_t state = {0};

    if (bbtc_ib_rectangular_prismatic_grain_geometry_validate_double(&geometry)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_ib_rectangular_prismatic_grain_evaluate_double(&geometry,
                                                            1.0,
                                                            &state)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (state.remaining_volume_m3               != 8.0  ||
        state.burning_surface_area_m2           != 24.0 ||
        state.remaining_regression_to_burnout_m != 1.0  ||
        state.consumed_volume_fraction          != 0.875)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verifies reduced propellant thermochemistry through the independent consumer.
 *
 * @details
 * This public-boundary fixture deliberately uses binary-exact values so the
 * test checks API visibility, linkage, native-double records, source semantics,
 * and field meaning without introducing tolerance noise. Detailed edge and
 * representability behavior remains in the dedicated IB0.4a unit test.
 *
 * @return `EXIT_SUCCESS` when the public thermochemical-source API produces
 *         the expected split masses and reaction-energy release; otherwise
 *         `EXIT_FAILURE`.
 */
static int
check_propellant_thermochemistry_contract(void)
{
    const bbtc_ib_propellant_thermochemistry_double_t thermochemistry =
    {
        .gas_product_mass_fraction = 0.75,
        .specific_reaction_internal_energy_release_j_per_kg = 4.0
    };

    bbtc_ib_propellant_thermochemical_source_double_t source = {0};

    if (bbtc_ib_propellant_thermochemistry_validate_double(&thermochemistry)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_ib_propellant_thermochemical_source_evaluate_double(&thermochemistry,
                                                                 2.0,
                                                                 &source)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (source.gas_product_mass_kg                != 1.5 ||
        source.condensed_product_mass_kg          != 0.5 ||
        source.reaction_internal_energy_release_j != 8.0)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}



/**
 * @brief Verifies pressure-power burn kinetics through an independent consumer.
 *
 * @details
 * The exact reference-pressure case verifies public umbrella-header visibility,
 * static-library linkage, model validation, common result layout, and exact
 * reference-state semantics without depending on transcendental tolerance.
 * Detailed boundary and numerical behavior remains in the dedicated IB0.4d
 * unit test.
 *
 * @return `EXIT_SUCCESS` when the public pressure-power API produces the exact
 *         reference burn rate; otherwise `EXIT_FAILURE`.
 */
static int
check_propellant_burn_kinetics_contract(void)
{
    const bbtc_ib_pressure_power_burn_kinetics_double_t model =
    {
        .reference_burn_rate_m_per_s    = 0.25,
        .reference_pressure_pa          = 100.0,
        .pressure_exponent              = 1.0,
        .minimum_calibrated_pressure_pa = 50.0,
        .maximum_calibrated_pressure_pa = 200.0
    };

    bbtc_ib_propellant_burn_kinetics_result_double_t result = {0};

    if (bbtc_ib_pressure_power_burn_kinetics_validate_double(&model)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_ib_pressure_power_burn_kinetics_evaluate_double(&model,
                                                             model.reference_pressure_pa,
                                                             &result)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED ||
        result.burn_rate_m_per_s   != model.reference_burn_rate_m_per_s)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verifies the pressure-burn table through an independent consumer.
 *
 * @details
 * An exact interior knot verifies public point/table declarations, borrowed
 * storage, static-library linkage, validation, evaluator dispatch, and exact
 * stored-knot semantics without depending on transcendental tolerances.
 *
 * @return `EXIT_SUCCESS` when the public table API returns the exact stored
 *         interior burn rate; otherwise `EXIT_FAILURE`.
 */
static int
check_pressure_burn_table_contract(void)
{
    const bbtc_ib_pressure_burn_point_double_t points[] =
    {
        { .pressure_pa = 1.0, .burn_rate_m_per_s = 1.0 },
        { .pressure_pa = 2.0, .burn_rate_m_per_s = 4.0 },
        { .pressure_pa = 4.0, .burn_rate_m_per_s = 16.0 }
    };

    const bbtc_ib_pressure_burn_table_double_t model =
    {
        .points = points,
        .point_count = 3u
    };

    bbtc_ib_propellant_burn_kinetics_result_double_t result = {0};

    if (bbtc_ib_pressure_burn_table_validate_double(&model)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_ib_pressure_burn_table_evaluate_double(&model,
                                                    points[1].pressure_pa,
                                                    &result)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (result.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED ||
        result.burn_rate_m_per_s   != points[1].burn_rate_m_per_s)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verifies whole-charge propellant mass coupling from a consumer.
 *
 * @details
 * Binary-exact values exercise umbrella-header visibility, linked evaluation,
 * concise result-field names, equivalent-population scaling, and the mass-rate
 * relation without introducing tolerance policy into the independent consumer.
 *
 * @return `EXIT_SUCCESS` when the public coupling API produces the expected
 *         whole-charge result; otherwise `EXIT_FAILURE`.
 */
static int
check_propellant_mass_contract(void)
{
    const bbtc_ib_propellant_charge_double_t charge =
    {
        .charge_mass_kg = 8.0,
        .condensed_phase_density_kg_per_m3 = 2.0
    };

    const bbtc_ib_propellant_grain_state_double_t grain_state =
    {
        .remaining_volume_m3 = 1.0,
        .burning_surface_area_m2 = 3.0,
        .remaining_regression_to_burnout_m = 0.5,
        .consumed_volume_fraction = 0.5
    };

    const bbtc_ib_propellant_burn_kinetics_result_double_t kinetics =
    {
        .applicability_flags = BBTC_APPLICABILITY_NONE_REPORTED,
        .burn_rate_m_per_s = 0.25
    };

    bbtc_ib_propellant_mass_result_double_t result = {0};

    if (bbtc_ib_propellant_mass_evaluate_double(&charge,
                                                2.0,
                                                &grain_state,
                                                &kinetics,
                                                &result)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (result.applicability_flags         != BBTC_APPLICABILITY_NONE_REPORTED||
        result.equivalent_population_scale != 2.0                             ||
        result.remaining_volume_m3         != 2.0                             ||
        result.burning_surface_area_m2     != 6.0                             ||
        result.remaining_mass_kg           != 4.0                             ||
        result.reacted_mass_kg             != 4.0                             ||
        result.reacted_mass_rate_kg_per_s  != 3.0)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Verifies thermochemical source-rate coupling from a consumer.
 *
 * @details
 * Binary-exact values exercise umbrella-header visibility, static-library
 * linkage, native-double source-rate fields, and propagation of upstream
 * applicability metadata without introducing tolerance policy into the
 * independent consumer.
 *
 * @return `EXIT_SUCCESS` when the public source-rate evaluator produces the
 *         expected instantaneous source terms; otherwise `EXIT_FAILURE`.
 */
static int
check_propellant_source_rate_contract(void)
{
    const bbtc_ib_propellant_thermochemistry_double_t thermochemistry =
    {
        .gas_product_mass_fraction = 0.75,
        .specific_reaction_internal_energy_release_j_per_kg = 4.0
    };

    const bbtc_ib_propellant_mass_result_double_t mass =
    {
        .applicability_flags =
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN,
        .equivalent_population_scale = 2.0,
        .remaining_volume_m3         = 2.0,
        .burning_surface_area_m2     = 6.0,
        .remaining_mass_kg           = 4.0,
        .reacted_mass_kg             = 4.0,
        .reacted_mass_rate_kg_per_s  = 2.0
    };

    bbtc_ib_propellant_source_rate_double_t result = {0};

    if (bbtc_ib_propellant_source_rate_evaluate_double(&thermochemistry,
                                                       &mass,
                                                       &result)
        != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (result.applicability_flags !=
            BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN  ||
        result.gas_product_mass_rate_kg_per_s       != 1.5 ||
        result.condensed_product_mass_rate_kg_per_s != 0.5 ||
        result.reaction_energy_release_rate_w       != 8.0)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}


/**
 * @brief Simple EB3.5 coefficient callback for the independent consumer.
 *
 * @details
 * The callback deliberately uses exact binary values so the consumer fixture
 * verifies public callback types, descriptor visibility, static-library
 * linkage, applicability propagation, and generic dispatch without importing
 * private BBTC headers or model-specific implementation details.
 */
static bbtc_status_e
consumer_aerodynamic_coefficient_provider(
    const void* const context,
    const double mach_number,
    const bbtc_eb_aerodynamic_angles_double_t* const aerodynamic_angles,
    bbtc_eb_aerodynamic_coefficient_result_double_t* const out_result
)
{
    (void)context;

    /*
     * Explicitly initialize the complete successful result. Downstream users
     * must not rely on the dispatcher's zero-entry state for omitted fields.
     */
    out_result->coefficients.force_x_coefficient = -mach_number;
    out_result->coefficients.force_y_coefficient =
        -aerodynamic_angles->sideslip_angle_rad;
    out_result->coefficients.force_z_coefficient = 0.0;
    out_result->coefficients.roll_moment_coefficient = 0.0;
    out_result->coefficients.pitch_moment_coefficient = 0.0;
    out_result->coefficients.yaw_moment_coefficient = 0.0;
    out_result->applicability_flags =
        BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN;

    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Verifies EB3.5 generic coefficient-provider dispatch from a consumer.
 *
 * @return `EXIT_SUCCESS` when the public provider boundary is visible, linked,
 *         and preserves callback output; otherwise `EXIT_FAILURE`.
 */
static int
check_external_ballistics_aerodynamic_coefficient_provider_contract(void)
{
    const bbtc_eb_aerodynamic_coefficient_provider_double_t provider =
    {
        .evaluate = consumer_aerodynamic_coefficient_provider,
        .context = NULL
    };

    const bbtc_eb_aerodynamic_angles_double_t angles =
    {
        .angle_of_attack_rad = 0.25,
        .sideslip_angle_rad = 0.5
    };

    bbtc_eb_aerodynamic_coefficient_result_double_t result = {0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            2.0,
            &angles,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result.coefficients.force_x_coefficient == -2.0
        && result.coefficients.force_y_coefficient == -0.5
        && result.applicability_flags
            == BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN
            ? EXIT_SUCCESS
            : EXIT_FAILURE;
}


/**
 * @brief Verify the public EB3.3-to-EB3.5 provider adapter from a consumer.
 *
 * @details
 * This proves that the adapter header is publicly installed/exposed, binding
 * preserves the borrowed model pointer, and evaluation works without private
 * BBTC implementation headers.
 */
static int
check_external_ballistics_basic_aerodynamic_model_provider_contract(void)
{
    const bbtc_eb_basic_aerodynamic_model_double_t model =
    {
        .zero_incidence_axial_force_coefficient = -0.25,
        .backward_minus_forward_axial_force_coefficient = -0.75,
        .transverse_force_slope_per_rad = 2.0,
        .transverse_moment_slope_per_rad = -0.5,
        .minimum_calibrated_mach = 0.0,
        .maximum_calibrated_mach = 3.0,
        .maximum_calibrated_incidence_rad = 1.0
    };

    bbtc_eb_aerodynamic_coefficient_provider_double_t provider = {0};

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &model,
            &provider
        ) != BBTC_STATUS_SUCCESS
        || provider.evaluate == NULL
        || provider.context != &model)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_aerodynamic_angles_double_t angles = {0};
    bbtc_eb_aerodynamic_coefficient_result_double_t result = {0};

    if (bbtc_eb_aerodynamic_coefficient_provider_evaluate_double(
            &provider,
            1.0,
            &angles,
            &result
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return result.coefficients.force_x_coefficient == -0.25
        && result.coefficients.force_y_coefficient == 0.0
        && result.coefficients.force_z_coefficient == 0.0
        && result.coefficients.roll_moment_coefficient == 0.0
        && result.coefficients.pitch_moment_coefficient == 0.0
        && result.coefficients.yaw_moment_coefficient == 0.0
        && result.applicability_flags == BBTC_APPLICABILITY_NONE_REPORTED
            ? EXIT_SUCCESS
            : EXIT_FAILURE;
}


/**
 * @brief Consumer-side inertial reference-frame fixture for EB3.5.
 */
static bbtc_status_e
consumer_inertial_aerodynamic_reference_frame(
    const void* const context,
    const bbtc_eb_vec3_double_t* const position,
    const double time_s,
    bbtc_eb_reference_frame_sample_double_t* const out_sample
)
{
    (void)context;
    (void)position;
    (void)time_s;

    *out_sample = (bbtc_eb_reference_frame_sample_double_t){0};
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Consumer-side atmosphere fixture for EB3.5.
 */
static bbtc_status_e
consumer_inertial_aerodynamic_environment(
    const void* const context,
    const bbtc_eb_vec3_double_t* const position,
    const double time_s,
    bbtc_eb_environment_sample_double_t* const out_sample
)
{
    (void)context;
    (void)position;
    (void)time_s;

    *out_sample = (bbtc_eb_environment_sample_double_t){0};
    out_sample->temperature_k = 300.0;
    out_sample->air_density_kg_per_m3 = 1.0;
    out_sample->speed_of_sound_m_per_s = 1.0;

    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Exercise complete EB3.5 composition as an independent consumer.
 */
static int
check_external_ballistics_inertial_aerodynamic_provider_contract(void)
{
    const bbtc_eb_basic_aerodynamic_model_double_t model =
    {
        .zero_incidence_axial_force_coefficient = -0.5,
        .backward_minus_forward_axial_force_coefficient = 0.0,
        .transverse_force_slope_per_rad = 0.0,
        .transverse_moment_slope_per_rad = 0.0,
        .minimum_calibrated_mach = 0.0,
        .maximum_calibrated_mach = 2.0,
        .maximum_calibrated_incidence_rad = 1.0
    };

    bbtc_eb_aerodynamic_coefficient_provider_double_t coefficient_provider =
        {0};

    if (bbtc_eb_basic_aerodynamic_model_provider_bind_double(
            &model,
            &coefficient_provider
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_inertial_aerodynamic_provider_config_double_t config =
    {
        .projectile =
        {
            .principal_inertia =
            {
                .moment_about_x_kg_m2 = 1.0,
                .moment_about_y_kg_m2 = 1.0,
                .moment_about_z_kg_m2 = 1.0
            },
            .mass_kg = 1.0,
            .reference_diameter_m = 1.0,
            .reference_area_m2 = 1.0
        },
        .constant_force_moment =
        {
            .applied_force_reference_n = { .x = 0.0, .y = 0.0, .z = 0.0 },
            .applied_moment_body_n_m = { .x = 0.0, .y = 0.0, .z = 0.0 }
        },
        .reference_frame_provider =
        {
            .sample = consumer_inertial_aerodynamic_reference_frame,
            .context = NULL
        },
        .environment_provider =
        {
            .sample = consumer_inertial_aerodynamic_environment,
            .context = NULL
        },
        .aerodynamic_coefficient_provider = coefficient_provider
    };

    const bbtc_eb_rigid_body_state_double_t state =
    {
        .orientation_world_from_body =
        {
            .w = 1.0
        },
        .velocity_m_per_s =
        {
            .x = 1.0
        }
    };

    bbtc_eb_inertial_aerodynamic_result_double_t direct = {0};

    if (bbtc_eb_inertial_aerodynamic_evaluate_double(
            &config,
            &state,
            &direct
        ) != BBTC_STATUS_SUCCESS
        || direct.derivative.position_derivative_reference_m_per_s.x != 1.0
        || direct.derivative.velocity_derivative_reference_m_per_s2.x != -0.25
        || direct.applicability_flags != BBTC_APPLICABILITY_NONE_REPORTED)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_state_derivative_provider_double_t provider = {0};

    if (bbtc_eb_inertial_aerodynamic_provider_bind_double(
            &config,
            &provider
        ) != BBTC_STATUS_SUCCESS
        || provider.evaluate == NULL
        || provider.context != &config)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    if (bbtc_eb_state_derivative_provider_evaluate_double(
            &provider,
            &state,
            &derivative
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return derivative.velocity_derivative_reference_m_per_s2.x == -0.25
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


/**
 * @brief Exercises public BBTC headers and linked diagnostic symbols.
 *
 * @return `EXIT_SUCCESS` when the external consumer contract works; otherwise
 *         `EXIT_FAILURE`.
 */
int main(void)
{

    if (check_propellant_grain_geometry_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_propellant_thermochemistry_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_propellant_burn_kinetics_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_pressure_burn_table_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_propellant_mass_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_propellant_source_rate_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;


    if (check_string(bbtc_status_string(BBTC_STATUS_SUCCESS),
                     "success")
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_precision_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_state_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_projectile_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_environment_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_relative_air_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_body_relative_air_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_aerodynamic_angles_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_basic_aerodynamic_model_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_aerodynamic_coefficient_provider_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_basic_aerodynamic_model_provider_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_inertial_aerodynamic_provider_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_aerodynamic_force_moment_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_constant_drag_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_environment_provider_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_reference_frame_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_reference_frame_provider_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_force_moment_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_state_derivative_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_state_derivative_provider_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_integrator_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_inertial_vacuum_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_external_ballistics_inertial_vacuum_provider_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_external_ballistics_inertial_constant_drag_provider_contract()
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }
    if (check_geometry_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_projectile_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_propellant_charge_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_loading_state_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_initial_gas_state_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_initial_propellant_condition_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_noble_abel_gas_model_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_first_order_virial_gas_model_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_initial_gas_closure_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_reduced_gas_thermodynamics_contract() != EXIT_SUCCESS)
        return EXIT_FAILURE;

    if (check_string(bbtc_ib_termination_string(BBTC_IB_TERMINATION_MUZZLE_EXIT),
                     "projectile reached muzzle exit")
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (check_string(bbtc_warning_flag_string(BBTC_WARNING_DATA_EXTRAPOLATED),
                     "data record extrapolated")
        != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return check_string(bbtc_applicability_flag_string(BBTC_APPLICABILITY_OUTSIDE_CALIBRATION_DOMAIN),
                        "outside documented calibration domain");
}

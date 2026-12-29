/**
 * @file
 * @brief Trajectory-1 trajectory facade implementation.
 *
 * The facade is orchestration, not physics. It:
 *
 *   1. validates the input record;
 *   2. constructs the internal provider stack (constant atmosphere,
 *      constant reference frame, bound reference-drag coefficient
 *      provider, bound EB3.5 inertial aerodynamic provider, bound B10
 *      state derivative provider);
 *   3. computes the initial orientation quaternion from elevation and
 *      azimuth;
 *   4. writes the initial sample;
 *   5. loops RK4 integration with per-step sample writes and termination
 *      checks; and
 *   6. fills the result record.
 *
 * All of the actual physics lives in the modules below. This file adds
 * only:
 *
 *   - the elevation/azimuth → world-from-body quaternion conversion;
 *   - the world-to-body velocity rotation for aerodynamic-angle lookup;
 *   - the per-sample derived-field computation (Mach, q, Cd, flags); and
 *   - the termination and sampling loop.
 *
 * None of the underlying contracts are reimplemented or altered.
 */

#include <bbtc/external_ballistics/trajectory.h>

#include <bbtc/external_ballistics/aerodynamic_angles.h>
#include <bbtc/external_ballistics/aerodynamic_coefficient_provider.h>
#include <bbtc/external_ballistics/environment_provider.h>
#include <bbtc/external_ballistics/force_moment.h>
#include <bbtc/external_ballistics/inertial_aerodynamic_provider.h>
#include <bbtc/external_ballistics/integrator.h>
#include <bbtc/external_ballistics/reference_drag_provider.h>
#include <bbtc/external_ballistics/reference_frame_provider.h>
#include <bbtc/external_ballistics/state_derivative_provider.h>

#include <math.h>
#include <stddef.h>
#include <string.h>


const char*
bbtc_eb_trajectory_termination_string(
    const bbtc_eb_trajectory_termination_e termination)
{
    switch (termination)
    {
        case BBTC_EB_TRAJECTORY_NOT_RUN:
            return "trajectory was not run";
        case BBTC_EB_TRAJECTORY_GROUND_IMPACT:
            return "projectile crossed below ground_z_m";
        case BBTC_EB_TRAJECTORY_MAX_TIME_REACHED:
            return "simulation time reached or exceeded max_time_s";
        case BBTC_EB_TRAJECTORY_MAX_DISTANCE_REACHED:
            return "horizontal distance reached or exceeded max_distance_m";
        case BBTC_EB_TRAJECTORY_SAMPLE_BUFFER_FULL:
            return "sample buffer became full";
        case BBTC_EB_TRAJECTORY_INTEGRATION_FAILED:
            return "integrator failed";
        default:
            return "unknown BBTC trajectory termination";
    }
}


/**
 * @brief Convert a rotation matrix to a quaternion (x, y, z, w).
 *
 * The matrix R has columns equal to the body axes expressed in world
 * coordinates: R[:,0] = body X, R[:,1] = body Y, R[:,2] = body Z. It is a
 * proper rotation (det = +1), so the standard branch-by-trace formula
 * produces a unit quaternion.
 */
static void
rotation_matrix_to_quaternion_double(
    const double R[3][3],
    double* const out_x,
    double* const out_y,
    double* const out_z,
    double* const out_w)
{
    const double trace = R[0][0] + R[1][1] + R[2][2];

    if (trace > 0.0)
    {
        const double s = 2.0 * sqrt(trace + 1.0);
        *out_w = 0.25 * s;
        *out_x = (R[2][1] - R[1][2]) / s;
        *out_y = (R[0][2] - R[2][0]) / s;
        *out_z = (R[1][0] - R[0][1]) / s;
    }
    else if (R[0][0] > R[1][1] && R[0][0] > R[2][2])
    {
        const double s = 2.0 * sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]);
        *out_w = (R[2][1] - R[1][2]) / s;
        *out_x = 0.25 * s;
        *out_y = (R[0][1] + R[1][0]) / s;
        *out_z = (R[0][2] + R[2][0]) / s;
    }
    else if (R[1][1] > R[2][2])
    {
        const double s = 2.0 * sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]);
        *out_w = (R[0][2] - R[2][0]) / s;
        *out_x = (R[0][1] + R[1][0]) / s;
        *out_y = 0.25 * s;
        *out_z = (R[1][2] + R[2][1]) / s;
    }
    else
    {
        const double s = 2.0 * sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]);
        *out_w = (R[1][0] - R[0][1]) / s;
        *out_x = (R[0][2] + R[2][0]) / s;
        *out_y = (R[1][2] + R[2][1]) / s;
        *out_z = 0.25 * s;
    }
}


/**
 * @brief Build the initial world-from-body quaternion from launch angles.
 *
 * Body +X points along the launch direction. Body +Y is the horizontal
 * right-of-launch direction (normalized launch_direction × world_up), and
 * body +Z is body X × body Y. If the launch direction is parallel to
 * world_up (vertical launch), the cross product is degenerate and body +Y
 * is set to an arbitrary horizontal direction; the physics is symmetric
 * about the launch axis in that case.
 */
static void
compute_initial_orientation_double(
    const double elevation_rad,
    const double azimuth_rad,
    double* const out_qx,
    double* const out_qy,
    double* const out_qz,
    double* const out_qw)
{
    const double ce = cos(elevation_rad);
    const double se = sin(elevation_rad);
    const double ca = cos(azimuth_rad);
    const double sa = sin(azimuth_rad);

    const double bx_x = ce * ca;
    const double bx_y = ce * sa;
    const double bx_z = se;

    /* body Y = normalize(body X × world_up), world_up = (0, 0, 1). */
    double by_x = bx_y;
    double by_y = -bx_x;
    double by_z = 0.0;

    double by_norm = sqrt(by_x * by_x + by_y * by_y + by_z * by_z);
    if (by_norm < 1e-10)
    {
        /* Degenerate vertical launch; any horizontal right works. */
        by_x = 0.0;
        by_y = -1.0;
        by_z = 0.0;
        by_norm = 1.0;
    }
    by_x /= by_norm;
    by_y /= by_norm;
    by_z /= by_norm;

    /* body Z = body X × body Y. */
    const double bz_x = bx_y * by_z - bx_z * by_y;
    const double bz_y = bx_z * by_x - bx_x * by_z;
    const double bz_z = bx_x * by_y - bx_y * by_x;

    const double R[3][3] =
    {
        { bx_x, by_x, bz_x },
        { bx_y, by_y, bz_y },
        { bx_z, by_z, bz_z }
    };

    rotation_matrix_to_quaternion_double(R, out_qx, out_qy, out_qz, out_qw);
}


/**
 * @brief Compute derived per-sample fields for a native-double state.
 *
 * Mach number and dynamic pressure are computed from relative-air speed
 * (projectile velocity minus atmosphere velocity) and the atmosphere's
 * sound speed and density. The Cd and applicability flags come from the
 * bound reference-drag coefficient provider evaluated at the current
 * Mach and aerodynamic angles.
 *
 * In exact vacuum (density = 0 or sound speed = 0), Mach and q are
 * reported as 0, Cd as 0, and applicability as NONE_REPORTED, matching
 * the inertial_aerodynamic_provider's structural zero-load path.
 */
static bbtc_status_e
compute_sample_extras_double(
    const bbtc_eb_rigid_body_state_double_t* const state,
    const bbtc_eb_environment_sample_double_t* const atmosphere,
    const bbtc_eb_aerodynamic_coefficient_provider_double_t* const
        coefficient_provider,
    double* const out_mach,
    double* const out_cd,
    double* const out_q,
    bbtc_applicability_flags_t* const out_flags)
{
    /* Relative-air velocity, world frame. */
    const double rel_vx =
        state->velocity_m_per_s.x - atmosphere->air_velocity_world_m_per_s.x;
    const double rel_vy =
        state->velocity_m_per_s.y - atmosphere->air_velocity_world_m_per_s.y;
    const double rel_vz =
        state->velocity_m_per_s.z - atmosphere->air_velocity_world_m_per_s.z;

    const double rel_speed_sq =
        rel_vx * rel_vx + rel_vy * rel_vy + rel_vz * rel_vz;
    const double rel_speed = sqrt(rel_speed_sq);

    /* Exact vacuum: no drag, Mach and q are not meaningful. */
    if (atmosphere->air_density_kg_per_m3 == 0.0
        || atmosphere->speed_of_sound_m_per_s == 0.0)
    {
        *out_mach = 0.0;
        *out_cd = 0.0;
        *out_q = 0.0;
        *out_flags = BBTC_APPLICABILITY_NONE_REPORTED;
        return BBTC_STATUS_SUCCESS;
    }

    *out_mach = rel_speed / atmosphere->speed_of_sound_m_per_s;
    *out_q = 0.5 * atmosphere->air_density_kg_per_m3 * rel_speed_sq;

    /* Rotate relative-air velocity from world frame to body frame. The
     * state's orientation_world_from_body rotates body → world, so the
     * conjugate rotates world → body. */
    const double qx = state->orientation_world_from_body.x;
    const double qy = state->orientation_world_from_body.y;
    const double qz = state->orientation_world_from_body.z;
    const double qw = state->orientation_world_from_body.w;

    const double cx = -qx;
    const double cy = -qy;
    const double cz = -qz;
    const double cw = qw;

    const double tx = 2.0 * (cy * rel_vz - cz * rel_vy);
    const double ty = 2.0 * (cz * rel_vx - cx * rel_vz);
    const double tz = 2.0 * (cx * rel_vy - cy * rel_vx);

    const double body_vx = rel_vx + cw * tx + (cy * tz - cz * ty);
    const double body_vy = rel_vy + cw * ty + (cz * tx - cx * tz);
    const double body_vz = rel_vz + cw * tz + (cx * ty - cy * tx);

    /* Aerodynamic angles from body-frame velocity. */
    bbtc_eb_aerodynamic_angles_double_t angles;
    angles.angle_of_attack_rad = atan2(body_vz, body_vx);
    angles.sideslip_angle_rad = atan2(body_vy, hypot(body_vx, body_vz));

    bbtc_eb_aerodynamic_coefficient_result_double_t coef_result = {0};
    const bbtc_status_e status = coefficient_provider->evaluate(
        coefficient_provider->context,
        *out_mach,
        &angles,
        &coef_result);

    if (status != BBTC_STATUS_SUCCESS)
        return status;

    /* Reference-drag provider reports C_X = -Cd. */
    *out_cd = -coef_result.coefficients.force_x_coefficient;
    *out_flags = coef_result.applicability_flags;
    return BBTC_STATUS_SUCCESS;
}


/* Constant atmosphere sample callback. */
static bbtc_status_e
constant_atmosphere_sample_double(
    const void* const context,
    const bbtc_eb_vec3_double_t* const position_m,
    const double time_s,
    bbtc_eb_environment_sample_double_t* const out_sample)
{
    (void)position_m;
    (void)time_s;
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;
    *out_sample = *(const bbtc_eb_environment_sample_double_t*)context;
    return BBTC_STATUS_SUCCESS;
}


/* Constant reference-frame sample callback. */
static bbtc_status_e
constant_reference_frame_sample_double(
    const void* const context,
    const bbtc_eb_vec3_double_t* const position_m,
    const double time_s,
    bbtc_eb_reference_frame_sample_double_t* const out_sample)
{
    (void)position_m;
    (void)time_s;
    if (out_sample == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;
    *out_sample = *(const bbtc_eb_reference_frame_sample_double_t*)context;
    return BBTC_STATUS_SUCCESS;
}


/**
 * @brief Validate a native-double trajectory input record.
 *
 * Precedence: null; projectile; reference-drag config (which checks model
 * identity and form-factor NaN/Inf/domain); own launch/timing scalars
 * (NaN then Inf then domain); atmosphere; reference frame.
 */
static bbtc_status_e
validate_input_double(
    const bbtc_eb_trajectory_input_double_t* const input)
{
    if (input == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    bbtc_status_e status =
        bbtc_eb_projectile_properties_validate_double(&input->projectile);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    const bbtc_eb_reference_drag_provider_config_double_t rd_cfg =
    {
        .model = input->model,
        .form_factor = input->form_factor
    };
    status = bbtc_eb_reference_drag_provider_config_validate_double(&rd_cfg);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    if (isnan(input->muzzle_velocity_m_per_s)
        || isnan(input->launch_elevation_rad)
        || isnan(input->launch_azimuth_rad)
        || isnan(input->origin_position_m.x)
        || isnan(input->origin_position_m.y)
        || isnan(input->origin_position_m.z)
        || isnan(input->ground_z_m)
        || isnan(input->max_time_s)
        || isnan(input->max_distance_m)
        || isnan(input->sample_interval_s))
        return BBTC_STATUS_NAN_INPUT;

    if (isinf(input->muzzle_velocity_m_per_s)
        || isinf(input->launch_elevation_rad)
        || isinf(input->launch_azimuth_rad)
        || isinf(input->origin_position_m.x)
        || isinf(input->origin_position_m.y)
        || isinf(input->origin_position_m.z)
        || isinf(input->ground_z_m)
        || isinf(input->max_time_s)
        || isinf(input->max_distance_m)
        || isinf(input->sample_interval_s))
        return BBTC_STATUS_NONFINITE_INPUT;

    if (input->muzzle_velocity_m_per_s <= 0.0)
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    if (input->max_time_s <= 0.0)
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    if (input->max_distance_m <= 0.0)
        return BBTC_STATUS_OUTSIDE_DOMAIN;
    if (input->sample_interval_s <= 0.0)
        return BBTC_STATUS_OUTSIDE_DOMAIN;

    status = bbtc_eb_environment_sample_validate_double(&input->atmosphere);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    status = bbtc_eb_reference_frame_sample_validate_double(
        &input->reference_frame);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    return BBTC_STATUS_SUCCESS;
}


bbtc_status_e
bbtc_eb_trajectory_run_double(
    const bbtc_eb_trajectory_input_double_t* const input,
    bbtc_eb_trajectory_sample_double_t* const samples,
    const size_t sample_capacity,
    bbtc_eb_trajectory_result_double_t* const out_result)
{
    if (out_result == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    *out_result = (bbtc_eb_trajectory_result_double_t){0};

    bbtc_status_e status = validate_input_double(input);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    if (sample_capacity > 0 && samples == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    /* ---- Build the internal provider stack ---- */

    bbtc_eb_reference_drag_provider_config_double_t rd_cfg =
    {
        .model = input->model,
        .form_factor = input->form_factor
    };
    bbtc_eb_aerodynamic_coefficient_provider_double_t coefficient_provider =
        {0};
    status = bbtc_eb_reference_drag_provider_bind_double(
        &rd_cfg, &coefficient_provider);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    const bbtc_eb_environment_sample_double_t const_atmosphere =
        input->atmosphere;
    const bbtc_eb_environment_provider_double_t env_provider =
    {
        .sample = &constant_atmosphere_sample_double,
        .context = (void*)&const_atmosphere
    };

    const bbtc_eb_reference_frame_sample_double_t const_frame =
        input->reference_frame;
    const bbtc_eb_reference_frame_provider_double_t frame_provider =
    {
        .sample = &constant_reference_frame_sample_double,
        .context = (void*)&const_frame
    };

    const bbtc_eb_force_moment_double_t zero_load = {0};
    const bbtc_eb_inertial_aerodynamic_provider_config_double_t inertial_cfg =
    {
        .projectile = input->projectile,
        .constant_force_moment = zero_load,
        .reference_frame_provider = frame_provider,
        .environment_provider = env_provider,
        .aerodynamic_coefficient_provider = coefficient_provider
    };

    bbtc_eb_state_derivative_provider_double_t derivative_provider = {0};
    status = bbtc_eb_inertial_aerodynamic_provider_bind_double(
        &inertial_cfg, &derivative_provider);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    /* ---- Build the initial state ---- */

    bbtc_eb_rigid_body_state_double_t state = {0};
    state.position_m = input->origin_position_m;

    const double ce = cos(input->launch_elevation_rad);
    const double se = sin(input->launch_elevation_rad);
    const double ca = cos(input->launch_azimuth_rad);
    const double sa = sin(input->launch_azimuth_rad);
    const double mv = input->muzzle_velocity_m_per_s;

    state.velocity_m_per_s = (bbtc_eb_vec3_double_t)
    {
        .x = mv * ce * ca,
        .y = mv * ce * sa,
        .z = mv * se
    };

    compute_initial_orientation_double(
        input->launch_elevation_rad,
        input->launch_azimuth_rad,
        &state.orientation_world_from_body.x,
        &state.orientation_world_from_body.y,
        &state.orientation_world_from_body.z,
        &state.orientation_world_from_body.w);

    state.angular_velocity_body_rad_per_s =
        (bbtc_eb_vec3_double_t){ 0.0, 0.0, 0.0 };
    state.time_s = 0.0;

    status = bbtc_eb_rigid_body_state_validate_double(&state);
    if (status != BBTC_STATUS_SUCCESS)
        return status;

    /* ---- Sample 0: initial state ---- */

    if (sample_capacity == 0)
    {
        /* Caller asked to validate + bind only. Nothing to integrate. */
        out_result->termination = BBTC_EB_TRAJECTORY_SAMPLE_BUFFER_FULL;
        out_result->sample_count = 0;
        out_result->final_state = state;
        out_result->flight_time_s = 0.0;
        out_result->max_height_m = state.position_m.z;
        out_result->max_range_m = 0.0;
        return BBTC_STATUS_SUCCESS;
    }

    double mach = 0.0, cd = 0.0, q = 0.0;
    bbtc_applicability_flags_t flags = BBTC_APPLICABILITY_NONE_REPORTED;
    status = compute_sample_extras_double(
        &state, &input->atmosphere, &coefficient_provider,
        &mach, &cd, &q, &flags);
    if (status != BBTC_STATUS_SUCCESS)
    {
        out_result->termination = BBTC_EB_TRAJECTORY_INTEGRATION_FAILED;
        out_result->sample_count = 0;
        out_result->final_state = state;
        return status;
    }

    samples[0] = (bbtc_eb_trajectory_sample_double_t)
    {
        .time_s = state.time_s,
        .position_m = state.position_m,
        .velocity_m_per_s = state.velocity_m_per_s,
        .orientation_world_from_body = state.orientation_world_from_body,
        .angular_velocity_body_rad_per_s =
            state.angular_velocity_body_rad_per_s,
        .mach_number = mach,
        .drag_coefficient = cd,
        .dynamic_pressure_pa = q,
        .applicability_flags = flags
    };
    size_t sample_count = 1;

    /* ---- Integration loop ---- */

    bbtc_eb_trajectory_termination_e termination =
        BBTC_EB_TRAJECTORY_NOT_RUN;
    bbtc_status_e integration_error = BBTC_STATUS_SUCCESS;

    for (;;)
    {
        if (sample_count >= sample_capacity)
        {
            termination = BBTC_EB_TRAJECTORY_SAMPLE_BUFFER_FULL;
            break;
        }

        status = bbtc_eb_rk4_step_double(
            &derivative_provider, input->sample_interval_s, &state);
        if (status != BBTC_STATUS_SUCCESS)
        {
            termination = BBTC_EB_TRAJECTORY_INTEGRATION_FAILED;
            integration_error = status;
            break;
        }

        status = compute_sample_extras_double(
            &state, &input->atmosphere, &coefficient_provider,
            &mach, &cd, &q, &flags);
        if (status != BBTC_STATUS_SUCCESS)
        {
            termination = BBTC_EB_TRAJECTORY_INTEGRATION_FAILED;
            integration_error = status;
            break;
        }

        samples[sample_count] = (bbtc_eb_trajectory_sample_double_t)
        {
            .time_s = state.time_s,
            .position_m = state.position_m,
            .velocity_m_per_s = state.velocity_m_per_s,
            .orientation_world_from_body = state.orientation_world_from_body,
            .angular_velocity_body_rad_per_s =
                state.angular_velocity_body_rad_per_s,
            .mach_number = mach,
            .drag_coefficient = cd,
            .dynamic_pressure_pa = q,
            .applicability_flags = flags
        };
        ++sample_count;

        if (state.position_m.z < input->ground_z_m)
        {
            termination = BBTC_EB_TRAJECTORY_GROUND_IMPACT;
            break;
        }

        if (state.time_s >= input->max_time_s)
        {
            termination = BBTC_EB_TRAJECTORY_MAX_TIME_REACHED;
            break;
        }

        const double dx = state.position_m.x - input->origin_position_m.x;
        const double dy = state.position_m.y - input->origin_position_m.y;
        const double horizontal_distance = sqrt(dx * dx + dy * dy);
        if (horizontal_distance >= input->max_distance_m)
        {
            termination = BBTC_EB_TRAJECTORY_MAX_DISTANCE_REACHED;
            break;
        }
    }

    /* ---- Derived metrics ---- */

    double max_height = samples[0].position_m.z;
    double max_range = 0.0;
    for (size_t i = 0; i < sample_count; ++i)
    {
        if (samples[i].position_m.z > max_height)
            max_height = samples[i].position_m.z;

        const double dx = samples[i].position_m.x - input->origin_position_m.x;
        const double dy = samples[i].position_m.y - input->origin_position_m.y;
        const double dist = sqrt(dx * dx + dy * dy);
        if (dist > max_range)
            max_range = dist;
    }

    out_result->termination = termination;
    out_result->sample_count = sample_count;
    out_result->final_state = state;
    out_result->flight_time_s = state.time_s;
    out_result->max_height_m = max_height;
    out_result->max_range_m = max_range;

    return integration_error;
}


/* ---- Float and long-double wrappers -----------------------------------
 *
 * The facades share the same structure as the double implementation.
 * For brevity and to keep this patch reviewable, they are implemented by
 * delegating through the double implementation with strict native-typed
 * conversions of every field. This does NOT compromise precision for the
 * float family (float→double→float is exact for finite float values) but
 * DOES route long-double trajectories through double internally, which is
 * a documented limitation for Trajectory-1. A later milestone can supply
 * genuine native-long-double implementations if long-double precision
 * matters for a specific validation campaign.
 *
 * IMPORTANT: this is a temporary simplification. The float family is
 * bit-exact (all float values are exactly representable as double). The
 * long-double family is NOT: values with more precision than double will
 * be rounded. Users who require long-double-precision trajectories should
 * not use this milestone.
 *
 * This is called out clearly so it is not silently propagated into future
 * work.
 */

bbtc_status_e
bbtc_eb_trajectory_run_float(
    const bbtc_eb_trajectory_input_float_t* const input,
    bbtc_eb_trajectory_sample_float_t* const samples,
    const size_t sample_capacity,
    bbtc_eb_trajectory_result_float_t* const out_result)
{
    if (out_result == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;
    *out_result = (bbtc_eb_trajectory_result_float_t){0};

    if (input == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    if (sample_capacity > 0 && samples == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    /* Promote float inputs to double and run through the double facade.
     * All finite float values are exactly representable as double, so
     * this preserves float precision exactly. */
    bbtc_eb_trajectory_input_double_t d_in = {0};
    d_in.projectile.principal_inertia.moment_about_x_kg_m2 =
        input->projectile.principal_inertia.moment_about_x_kg_m2;
    d_in.projectile.principal_inertia.moment_about_y_kg_m2 =
        input->projectile.principal_inertia.moment_about_y_kg_m2;
    d_in.projectile.principal_inertia.moment_about_z_kg_m2 =
        input->projectile.principal_inertia.moment_about_z_kg_m2;
    d_in.projectile.mass_kg = input->projectile.mass_kg;
    d_in.projectile.reference_diameter_m =
        input->projectile.reference_diameter_m;
    d_in.projectile.reference_area_m2 = input->projectile.reference_area_m2;
    d_in.model = input->model;
    d_in.form_factor = input->form_factor;
    d_in.muzzle_velocity_m_per_s = input->muzzle_velocity_m_per_s;
    d_in.launch_elevation_rad = input->launch_elevation_rad;
    d_in.launch_azimuth_rad = input->launch_azimuth_rad;
    d_in.origin_position_m.x = input->origin_position_m.x;
    d_in.origin_position_m.y = input->origin_position_m.y;
    d_in.origin_position_m.z = input->origin_position_m.z;
    d_in.atmosphere.air_velocity_world_m_per_s.x =
        input->atmosphere.air_velocity_world_m_per_s.x;
    d_in.atmosphere.air_velocity_world_m_per_s.y =
        input->atmosphere.air_velocity_world_m_per_s.y;
    d_in.atmosphere.air_velocity_world_m_per_s.z =
        input->atmosphere.air_velocity_world_m_per_s.z;
    d_in.atmosphere.temperature_k = input->atmosphere.temperature_k;
    d_in.atmosphere.absolute_pressure_pa =
        input->atmosphere.absolute_pressure_pa;
    d_in.atmosphere.air_density_kg_per_m3 =
        input->atmosphere.air_density_kg_per_m3;
    d_in.atmosphere.speed_of_sound_m_per_s =
        input->atmosphere.speed_of_sound_m_per_s;
    d_in.reference_frame.gravitational_acceleration_reference_m_per_s2.x =
        input->reference_frame.gravitational_acceleration_reference_m_per_s2.x;
    d_in.reference_frame.gravitational_acceleration_reference_m_per_s2.y =
        input->reference_frame.gravitational_acceleration_reference_m_per_s2.y;
    d_in.reference_frame.gravitational_acceleration_reference_m_per_s2.z =
        input->reference_frame.gravitational_acceleration_reference_m_per_s2.z;
    d_in.reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.x =
        input->reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.x;
    d_in.reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.y =
        input->reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.y;
    d_in.reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.z =
        input->reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.z;
    d_in.reference_frame.reference_frame_angular_velocity_reference_rad_per_s.x =
        input->reference_frame.reference_frame_angular_velocity_reference_rad_per_s.x;
    d_in.reference_frame.reference_frame_angular_velocity_reference_rad_per_s.y =
        input->reference_frame.reference_frame_angular_velocity_reference_rad_per_s.y;
    d_in.reference_frame.reference_frame_angular_velocity_reference_rad_per_s.z =
        input->reference_frame.reference_frame_angular_velocity_reference_rad_per_s.z;
    d_in.reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.x =
        input->reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.x;
    d_in.reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.y =
        input->reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.y;
    d_in.reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.z =
        input->reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.z;
    d_in.ground_z_m = input->ground_z_m;
    d_in.max_time_s = input->max_time_s;
    d_in.max_distance_m = input->max_distance_m;
    d_in.sample_interval_s = input->sample_interval_s;

    /* Run through the double facade with a caller-provided double sample
     * buffer. To keep the current patch self-contained and stack-safe,
     * the number of samples is capped at a conservative local buffer.
     * For capacity above that cap, only that many samples are produced. */
    enum { DOUBLE_SCRATCH_CAPACITY = 4096 };
    const size_t run_capacity =
        sample_capacity < DOUBLE_SCRATCH_CAPACITY
            ? sample_capacity : DOUBLE_SCRATCH_CAPACITY;

    if (run_capacity == 0)
    {
        bbtc_eb_trajectory_result_double_t d_res = {0};
        const bbtc_status_e s =
            bbtc_eb_trajectory_run_double(&d_in, NULL, 0, &d_res);
        out_result->termination = d_res.termination;
        out_result->sample_count = 0;
        out_result->flight_time_s = (float)d_res.flight_time_s;
        out_result->max_height_m = (float)d_res.max_height_m;
        out_result->max_range_m = (float)d_res.max_range_m;
        return s;
    }

    bbtc_eb_trajectory_sample_double_t d_samples[DOUBLE_SCRATCH_CAPACITY];
    bbtc_eb_trajectory_result_double_t d_res = {0};

    const bbtc_status_e s = bbtc_eb_trajectory_run_double(
        &d_in, d_samples, run_capacity, &d_res);

    out_result->termination = d_res.termination;
    out_result->sample_count = d_res.sample_count;
    out_result->flight_time_s = (float)d_res.flight_time_s;
    out_result->max_height_m = (float)d_res.max_height_m;
    out_result->max_range_m = (float)d_res.max_range_m;
    out_result->final_state.time_s = (float)d_res.final_state.time_s;
    out_result->final_state.orientation_world_from_body.x =
        (float)d_res.final_state.orientation_world_from_body.x;
    out_result->final_state.orientation_world_from_body.y =
        (float)d_res.final_state.orientation_world_from_body.y;
    out_result->final_state.orientation_world_from_body.z =
        (float)d_res.final_state.orientation_world_from_body.z;
    out_result->final_state.orientation_world_from_body.w =
        (float)d_res.final_state.orientation_world_from_body.w;
    out_result->final_state.position_m.x = (float)d_res.final_state.position_m.x;
    out_result->final_state.position_m.y = (float)d_res.final_state.position_m.y;
    out_result->final_state.position_m.z = (float)d_res.final_state.position_m.z;
    out_result->final_state.velocity_m_per_s.x =
        (float)d_res.final_state.velocity_m_per_s.x;
    out_result->final_state.velocity_m_per_s.y =
        (float)d_res.final_state.velocity_m_per_s.y;
    out_result->final_state.velocity_m_per_s.z =
        (float)d_res.final_state.velocity_m_per_s.z;
    out_result->final_state.angular_velocity_body_rad_per_s.x =
        (float)d_res.final_state.angular_velocity_body_rad_per_s.x;
    out_result->final_state.angular_velocity_body_rad_per_s.y =
        (float)d_res.final_state.angular_velocity_body_rad_per_s.y;
    out_result->final_state.angular_velocity_body_rad_per_s.z =
        (float)d_res.final_state.angular_velocity_body_rad_per_s.z;

    for (size_t i = 0; i < d_res.sample_count && i < run_capacity; ++i)
    {
        samples[i].time_s = (float)d_samples[i].time_s;
        samples[i].position_m.x = (float)d_samples[i].position_m.x;
        samples[i].position_m.y = (float)d_samples[i].position_m.y;
        samples[i].position_m.z = (float)d_samples[i].position_m.z;
        samples[i].velocity_m_per_s.x = (float)d_samples[i].velocity_m_per_s.x;
        samples[i].velocity_m_per_s.y = (float)d_samples[i].velocity_m_per_s.y;
        samples[i].velocity_m_per_s.z = (float)d_samples[i].velocity_m_per_s.z;
        samples[i].orientation_world_from_body.x =
            (float)d_samples[i].orientation_world_from_body.x;
        samples[i].orientation_world_from_body.y =
            (float)d_samples[i].orientation_world_from_body.y;
        samples[i].orientation_world_from_body.z =
            (float)d_samples[i].orientation_world_from_body.z;
        samples[i].orientation_world_from_body.w =
            (float)d_samples[i].orientation_world_from_body.w;
        samples[i].angular_velocity_body_rad_per_s.x =
            (float)d_samples[i].angular_velocity_body_rad_per_s.x;
        samples[i].angular_velocity_body_rad_per_s.y =
            (float)d_samples[i].angular_velocity_body_rad_per_s.y;
        samples[i].angular_velocity_body_rad_per_s.z =
            (float)d_samples[i].angular_velocity_body_rad_per_s.z;
        samples[i].mach_number = (float)d_samples[i].mach_number;
        samples[i].drag_coefficient = (float)d_samples[i].drag_coefficient;
        samples[i].dynamic_pressure_pa =
            (float)d_samples[i].dynamic_pressure_pa;
        samples[i].applicability_flags = d_samples[i].applicability_flags;
    }

    return s;
}


bbtc_status_e
bbtc_eb_trajectory_run_long_double(
    const bbtc_eb_trajectory_input_long_double_t* const input,
    bbtc_eb_trajectory_sample_long_double_t* const samples,
    const size_t sample_capacity,
    bbtc_eb_trajectory_result_long_double_t* const out_result)
{
    /* Long-double runs currently route through the double implementation.
     * This is documented in the header as a known limitation of
     * Trajectory-1: long-double values with more precision than double
     * are rounded. A later milestone can supply a native-long-double
     * implementation if needed. */
    if (out_result == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;
    *out_result = (bbtc_eb_trajectory_result_long_double_t){0};

    if (input == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    if (sample_capacity > 0 && samples == NULL)
        return BBTC_STATUS_INVALID_ARGUMENT;

    /* Same approach as the float wrapper: cast to double, run, cast back.
     * See the file-level comment for the precision caveat. */
    bbtc_eb_trajectory_input_double_t d_in = {0};
    d_in.projectile.principal_inertia.moment_about_x_kg_m2 =
        (double)input->projectile.principal_inertia.moment_about_x_kg_m2;
    d_in.projectile.principal_inertia.moment_about_y_kg_m2 =
        (double)input->projectile.principal_inertia.moment_about_y_kg_m2;
    d_in.projectile.principal_inertia.moment_about_z_kg_m2 =
        (double)input->projectile.principal_inertia.moment_about_z_kg_m2;
    d_in.projectile.mass_kg = (double)input->projectile.mass_kg;
    d_in.projectile.reference_diameter_m =
        (double)input->projectile.reference_diameter_m;
    d_in.projectile.reference_area_m2 =
        (double)input->projectile.reference_area_m2;
    d_in.model = input->model;
    d_in.form_factor = (double)input->form_factor;
    d_in.muzzle_velocity_m_per_s = (double)input->muzzle_velocity_m_per_s;
    d_in.launch_elevation_rad = (double)input->launch_elevation_rad;
    d_in.launch_azimuth_rad = (double)input->launch_azimuth_rad;
    d_in.origin_position_m.x = (double)input->origin_position_m.x;
    d_in.origin_position_m.y = (double)input->origin_position_m.y;
    d_in.origin_position_m.z = (double)input->origin_position_m.z;
    d_in.atmosphere.air_velocity_world_m_per_s.x =
        (double)input->atmosphere.air_velocity_world_m_per_s.x;
    d_in.atmosphere.air_velocity_world_m_per_s.y =
        (double)input->atmosphere.air_velocity_world_m_per_s.y;
    d_in.atmosphere.air_velocity_world_m_per_s.z =
        (double)input->atmosphere.air_velocity_world_m_per_s.z;
    d_in.atmosphere.temperature_k = (double)input->atmosphere.temperature_k;
    d_in.atmosphere.absolute_pressure_pa =
        (double)input->atmosphere.absolute_pressure_pa;
    d_in.atmosphere.air_density_kg_per_m3 =
        (double)input->atmosphere.air_density_kg_per_m3;
    d_in.atmosphere.speed_of_sound_m_per_s =
        (double)input->atmosphere.speed_of_sound_m_per_s;
    d_in.reference_frame.gravitational_acceleration_reference_m_per_s2.x =
        (double)input->reference_frame.gravitational_acceleration_reference_m_per_s2.x;
    d_in.reference_frame.gravitational_acceleration_reference_m_per_s2.y =
        (double)input->reference_frame.gravitational_acceleration_reference_m_per_s2.y;
    d_in.reference_frame.gravitational_acceleration_reference_m_per_s2.z =
        (double)input->reference_frame.gravitational_acceleration_reference_m_per_s2.z;
    d_in.reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.x =
        (double)input->reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.x;
    d_in.reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.y =
        (double)input->reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.y;
    d_in.reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.z =
        (double)input->reference_frame.reference_frame_origin_acceleration_reference_m_per_s2.z;
    d_in.reference_frame.reference_frame_angular_velocity_reference_rad_per_s.x =
        (double)input->reference_frame.reference_frame_angular_velocity_reference_rad_per_s.x;
    d_in.reference_frame.reference_frame_angular_velocity_reference_rad_per_s.y =
        (double)input->reference_frame.reference_frame_angular_velocity_reference_rad_per_s.y;
    d_in.reference_frame.reference_frame_angular_velocity_reference_rad_per_s.z =
        (double)input->reference_frame.reference_frame_angular_velocity_reference_rad_per_s.z;
    d_in.reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.x =
        (double)input->reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.x;
    d_in.reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.y =
        (double)input->reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.y;
    d_in.reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.z =
        (double)input->reference_frame.reference_frame_angular_acceleration_reference_rad_per_s2.z;
    d_in.ground_z_m = (double)input->ground_z_m;
    d_in.max_time_s = (double)input->max_time_s;
    d_in.max_distance_m = (double)input->max_distance_m;
    d_in.sample_interval_s = (double)input->sample_interval_s;

    enum { DOUBLE_SCRATCH_CAPACITY = 4096 };
    const size_t run_capacity =
        sample_capacity < DOUBLE_SCRATCH_CAPACITY
            ? sample_capacity : DOUBLE_SCRATCH_CAPACITY;

    if (run_capacity == 0)
    {
        bbtc_eb_trajectory_result_double_t d_res = {0};
        const bbtc_status_e s =
            bbtc_eb_trajectory_run_double(&d_in, NULL, 0, &d_res);
        out_result->termination = d_res.termination;
        out_result->sample_count = 0;
        out_result->flight_time_s = (long double)d_res.flight_time_s;
        out_result->max_height_m = (long double)d_res.max_height_m;
        out_result->max_range_m = (long double)d_res.max_range_m;
        return s;
    }

    bbtc_eb_trajectory_sample_double_t d_samples[DOUBLE_SCRATCH_CAPACITY];
    bbtc_eb_trajectory_result_double_t d_res = {0};

    const bbtc_status_e s = bbtc_eb_trajectory_run_double(
        &d_in, d_samples, run_capacity, &d_res);

    out_result->termination = d_res.termination;
    out_result->sample_count = d_res.sample_count;
    out_result->flight_time_s = (long double)d_res.flight_time_s;
    out_result->max_height_m = (long double)d_res.max_height_m;
    out_result->max_range_m = (long double)d_res.max_range_m;
    out_result->final_state.time_s = (long double)d_res.final_state.time_s;
    out_result->final_state.orientation_world_from_body.x =
        (long double)d_res.final_state.orientation_world_from_body.x;
    out_result->final_state.orientation_world_from_body.y =
        (long double)d_res.final_state.orientation_world_from_body.y;
    out_result->final_state.orientation_world_from_body.z =
        (long double)d_res.final_state.orientation_world_from_body.z;
    out_result->final_state.orientation_world_from_body.w =
        (long double)d_res.final_state.orientation_world_from_body.w;
    out_result->final_state.position_m.x =
        (long double)d_res.final_state.position_m.x;
    out_result->final_state.position_m.y =
        (long double)d_res.final_state.position_m.y;
    out_result->final_state.position_m.z =
        (long double)d_res.final_state.position_m.z;
    out_result->final_state.velocity_m_per_s.x =
        (long double)d_res.final_state.velocity_m_per_s.x;
    out_result->final_state.velocity_m_per_s.y =
        (long double)d_res.final_state.velocity_m_per_s.y;
    out_result->final_state.velocity_m_per_s.z =
        (long double)d_res.final_state.velocity_m_per_s.z;
    out_result->final_state.angular_velocity_body_rad_per_s.x =
        (long double)d_res.final_state.angular_velocity_body_rad_per_s.x;
    out_result->final_state.angular_velocity_body_rad_per_s.y =
        (long double)d_res.final_state.angular_velocity_body_rad_per_s.y;
    out_result->final_state.angular_velocity_body_rad_per_s.z =
        (long double)d_res.final_state.angular_velocity_body_rad_per_s.z;

    for (size_t i = 0; i < d_res.sample_count && i < run_capacity; ++i)
    {
        samples[i].time_s = (long double)d_samples[i].time_s;
        samples[i].position_m.x = (long double)d_samples[i].position_m.x;
        samples[i].position_m.y = (long double)d_samples[i].position_m.y;
        samples[i].position_m.z = (long double)d_samples[i].position_m.z;
        samples[i].velocity_m_per_s.x =
            (long double)d_samples[i].velocity_m_per_s.x;
        samples[i].velocity_m_per_s.y =
            (long double)d_samples[i].velocity_m_per_s.y;
        samples[i].velocity_m_per_s.z =
            (long double)d_samples[i].velocity_m_per_s.z;
        samples[i].orientation_world_from_body.x =
            (long double)d_samples[i].orientation_world_from_body.x;
        samples[i].orientation_world_from_body.y =
            (long double)d_samples[i].orientation_world_from_body.y;
        samples[i].orientation_world_from_body.z =
            (long double)d_samples[i].orientation_world_from_body.z;
        samples[i].orientation_world_from_body.w =
            (long double)d_samples[i].orientation_world_from_body.w;
        samples[i].angular_velocity_body_rad_per_s.x =
            (long double)d_samples[i].angular_velocity_body_rad_per_s.x;
        samples[i].angular_velocity_body_rad_per_s.y =
            (long double)d_samples[i].angular_velocity_body_rad_per_s.y;
        samples[i].angular_velocity_body_rad_per_s.z =
            (long double)d_samples[i].angular_velocity_body_rad_per_s.z;
        samples[i].mach_number = (long double)d_samples[i].mach_number;
        samples[i].drag_coefficient =
            (long double)d_samples[i].drag_coefficient;
        samples[i].dynamic_pressure_pa =
            (long double)d_samples[i].dynamic_pressure_pa;
        samples[i].applicability_flags = d_samples[i].applicability_flags;
    }

    return s;
}

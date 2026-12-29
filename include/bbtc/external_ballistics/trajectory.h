/**
 * @file trajectory.h
 * @brief Trajectory-1: public external-ballistics trajectory facade.
 *
 * This module wraps the complete EB3.5 inertial aerodynamic composition and
 * the EB0.1-B11 fixed-step RK4 integrator into a single public operation:
 * given a projectile, a reference drag model, launch conditions, an
 * atmosphere, and a reference frame, produce a sampled trajectory from
 * launch to a termination condition.
 *
 * @par Physical scope
 *
 * The facade consumes the currently available aerodynamic physics: the
 * Drag-1b4 reference-drag provider (axial-only zero-yaw drag driven by
 * authenticated historical reference curves) composed with gravity through
 * EB3.5/EB1.1. It does not add transverse forces, moments, spin effects,
 * or a position-varying atmosphere. What it produces is a 6DOF rigid-body
 * trajectory whose only aerodynamic load is axial drag from a reference
 * Cd(Mach) model.
 *
 * A caller who wants a higher-fidelity aerodynamic model composes one from
 * the underlying provider APIs directly and drives the integrator with
 * their own loop; this facade is the convenience path for the current
 * physics only.
 *
 * @par Sample cadence
 *
 * The integration step and the sample interval are the same value:
 * `sample_interval_s`. One RK4 step is taken per sample, and one sample is
 * emitted per RK4 step. This keeps the facade simple and predictable: the
 * caller directly controls both the numerical accuracy and the output
 * density with a single parameter.
 *
 * The final sample may occur at a time slightly past `max_time_s` because
 * RK4 takes fixed steps and does not split a step to hit an exact time.
 * `result.flight_time_s` reports the actual final time, not the requested
 * maximum.
 *
 * @par Initial orientation
 *
 * The initial state is constructed so that the projectile's body +X axis
 * points along the launch direction. This is the standard "barrel points
 * the projectile" assumption and makes the initial angle of attack exactly
 * zero, matching the zero-yaw drag model at the moment of launch. During
 * flight the body orientation is held fixed by the current physics (no
 * aerodynamic moments), so the projectile does not weathercock as gravity
 * pulls the velocity down. The applicability flags reflect this honestly:
 * after launch, alpha becomes nonzero, and the coefficient provider
 * reports REQUESTED_EFFECT_APPROXIMATED for the rest of the trajectory.
 *
 * @par Termination
 *
 * The run ends when one of the following occurs:
 *
 *   - the projectile position drops below `ground_z_m` (GROUND_IMPACT);
 *   - the simulation time reaches or exceeds `max_time_s` (MAX_TIME_REACHED);
 *   - the horizontal distance from `origin_position_m` reaches or exceeds
 *     `max_distance_m` (MAX_DISTANCE_REACHED);
 *   - the provided sample buffer is full (SAMPLE_BUFFER_FULL); or
 *   - the integrator returns an error status (INTEGRATION_FAILED).
 *
 * Ground impact is checked against `state.position_m.z < ground_z_m`. If
 * the initial position is already below `ground_z_m`, the run terminates
 * with GROUND_IMPACT before any integration step is taken.
 *
 * @par Return status vs termination reason
 *
 * The function's return value reports startup failures (input validation,
 * provider binding) and integration failures. The `termination` field on
 * the result record reports what ended the run in all cases.
 *
 *   - Return `BBTC_STATUS_SUCCESS` with termination in
 *     {GROUND_IMPACT, MAX_TIME_REACHED, MAX_DISTANCE_REACHED,
 *      SAMPLE_BUFFER_FULL}: the requested trajectory was successfully
 *     simulated and stopped for the indicated reason.
 *   - Return any non-SUCCESS status with termination in {NOT_RUN,
 *     INTEGRATION_FAILED}: simulation could not be completed.
 *     `NOT_RUN` indicates the run never started (validation/binding failed).
 *     `INTEGRATION_FAILED` indicates the run started but could not continue
 *     (typically a coefficient-provider domain error or numerical failure).
 *
 * @par Precision
 *
 * Three independent native-precision entry points (`float`, `double`,
 * `long double`) exist. Each retains its precision throughout: the
 * orientation quaternion, velocity, position, and every intermediate
 * computation stay in the chosen scalar family. No cross-precision casting
 * occurs.
 *
 * @par Lifetime, ownership, and thread safety
 *
 * All input records are borrowed for the duration of the call. The sample
 * buffer is caller-owned; the facade writes up to `sample_capacity`
 * records and reports the actual count in `result.sample_count`. The
 * result record is written transactionally: on any failure with a nonnull
 * `out_result`, `*out_result` is set to an all-zero record with
 * `termination == NOT_RUN` (except when integration started and then
 * failed, in which case the final state is preserved for diagnostic
 * inspection).
 *
 * The facade allocates nothing, does no I/O, and holds no persistent
 * state. Calls are reentrant with respect to distinct output buffers.
 */
#ifndef BBTC_EXTERNAL_BALLISTICS_TRAJECTORY_H
#define BBTC_EXTERNAL_BALLISTICS_TRAJECTORY_H 1

#include <bbtc/external_ballistics/environment.h>
#include <bbtc/external_ballistics/projectile.h>
#include <bbtc/external_ballistics/quaternion.h>
#include <bbtc/external_ballistics/reference_drag_catalog.h>
#include <bbtc/external_ballistics/reference_frame.h>
#include <bbtc/external_ballistics/state.h>
#include <bbtc/external_ballistics/vector.h>
#include <bbtc/diagnostics.h>
#include <bbtc/status.h>

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
    extern "C" {
#endif

/**
 * @brief Reason a trajectory run ended.
 *
 * Independent of ::bbtc_ib_termination_e. External-ballistics termination
 * describes the flight-phase endpoint; internal-ballistics termination
 * describes a muzzle-exit process. No cross-enum conversion is defined.
 */
typedef enum bbtc_eb_trajectory_termination : uint8_t
{
    /** Simulation was never started (validation or setup failure). */
    BBTC_EB_TRAJECTORY_NOT_RUN = 0,

    /** The projectile position crossed below ground_z_m. */
    BBTC_EB_TRAJECTORY_GROUND_IMPACT = 1,

    /** The simulation time reached or exceeded max_time_s. */
    BBTC_EB_TRAJECTORY_MAX_TIME_REACHED = 2,

    /** Horizontal distance from origin reached or exceeded max_distance_m. */
    BBTC_EB_TRAJECTORY_MAX_DISTANCE_REACHED = 3,

    /** The caller-provided sample buffer filled before other terminations. */
    BBTC_EB_TRAJECTORY_SAMPLE_BUFFER_FULL = 4,

    /** The integrator failed and could not advance the state further. */
    BBTC_EB_TRAJECTORY_INTEGRATION_FAILED = 5
}
bbtc_eb_trajectory_termination_e;

/**
 * @brief Returns immutable, nonlocalized text for a termination value.
 *
 * Unrecognized values return "unknown BBTC trajectory termination". The
 * returned pointer is process-lifetime static storage and must not be
 * modified or freed.
 */
const char*
bbtc_eb_trajectory_termination_string(
    bbtc_eb_trajectory_termination_e termination);

/** @brief One native-float trajectory sample. */
typedef struct bbtc_eb_trajectory_sample_float_t
{
    float time_s;
    bbtc_eb_vec3_float_t position_m;
    bbtc_eb_vec3_float_t velocity_m_per_s;
    bbtc_eb_quat_float_t orientation_world_from_body;
    bbtc_eb_vec3_float_t angular_velocity_body_rad_per_s;
    float mach_number;
    float drag_coefficient;
    float dynamic_pressure_pa;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_trajectory_sample_float_t;

/** @brief One native-double trajectory sample. */
typedef struct bbtc_eb_trajectory_sample_double_t
{
    double time_s;
    bbtc_eb_vec3_double_t position_m;
    bbtc_eb_vec3_double_t velocity_m_per_s;
    bbtc_eb_quat_double_t orientation_world_from_body;
    bbtc_eb_vec3_double_t angular_velocity_body_rad_per_s;
    double mach_number;
    double drag_coefficient;
    double dynamic_pressure_pa;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_trajectory_sample_double_t;

/** @brief One native-long-double trajectory sample. */
typedef struct bbtc_eb_trajectory_sample_long_double_t
{
    long double time_s;
    bbtc_eb_vec3_long_double_t position_m;
    bbtc_eb_vec3_long_double_t velocity_m_per_s;
    bbtc_eb_quat_long_double_t orientation_world_from_body;
    bbtc_eb_vec3_long_double_t angular_velocity_body_rad_per_s;
    long double mach_number;
    long double drag_coefficient;
    long double dynamic_pressure_pa;
    bbtc_applicability_flags_t applicability_flags;
}
bbtc_eb_trajectory_sample_long_double_t;

/** @brief Native-float trajectory input record. */
typedef struct bbtc_eb_trajectory_input_float_t
{
    bbtc_eb_projectile_properties_float_t projectile;
    bbtc_eb_reference_drag_model_e model;
    float form_factor;
    float muzzle_velocity_m_per_s;
    float launch_elevation_rad;
    float launch_azimuth_rad;
    bbtc_eb_vec3_float_t origin_position_m;
    bbtc_eb_environment_sample_float_t atmosphere;
    bbtc_eb_reference_frame_sample_float_t reference_frame;
    float ground_z_m;
    float max_time_s;
    float max_distance_m;
    float sample_interval_s;
}
bbtc_eb_trajectory_input_float_t;

/** @brief Native-double trajectory input record. */
typedef struct bbtc_eb_trajectory_input_double_t
{
    bbtc_eb_projectile_properties_double_t projectile;
    bbtc_eb_reference_drag_model_e model;
    double form_factor;
    double muzzle_velocity_m_per_s;
    double launch_elevation_rad;
    double launch_azimuth_rad;
    bbtc_eb_vec3_double_t origin_position_m;
    bbtc_eb_environment_sample_double_t atmosphere;
    bbtc_eb_reference_frame_sample_double_t reference_frame;
    double ground_z_m;
    double max_time_s;
    double max_distance_m;
    double sample_interval_s;
}
bbtc_eb_trajectory_input_double_t;

/** @brief Native-long-double trajectory input record. */
typedef struct bbtc_eb_trajectory_input_long_double_t
{
    bbtc_eb_projectile_properties_long_double_t projectile;
    bbtc_eb_reference_drag_model_e model;
    long double form_factor;
    long double muzzle_velocity_m_per_s;
    long double launch_elevation_rad;
    long double launch_azimuth_rad;
    bbtc_eb_vec3_long_double_t origin_position_m;
    bbtc_eb_environment_sample_long_double_t atmosphere;
    bbtc_eb_reference_frame_sample_long_double_t reference_frame;
    long double ground_z_m;
    long double max_time_s;
    long double max_distance_m;
    long double sample_interval_s;
}
bbtc_eb_trajectory_input_long_double_t;

/** @brief Native-float trajectory result record. */
typedef struct bbtc_eb_trajectory_result_float_t
{
    bbtc_eb_trajectory_termination_e termination;
    size_t sample_count;
    bbtc_eb_rigid_body_state_float_t final_state;
    float flight_time_s;
    float max_height_m;
    float max_range_m;
}
bbtc_eb_trajectory_result_float_t;

/** @brief Native-double trajectory result record. */
typedef struct bbtc_eb_trajectory_result_double_t
{
    bbtc_eb_trajectory_termination_e termination;
    size_t sample_count;
    bbtc_eb_rigid_body_state_double_t final_state;
    double flight_time_s;
    double max_height_m;
    double max_range_m;
}
bbtc_eb_trajectory_result_double_t;

/** @brief Native-long-double trajectory result record. */
typedef struct bbtc_eb_trajectory_result_long_double_t
{
    bbtc_eb_trajectory_termination_e termination;
    size_t sample_count;
    bbtc_eb_rigid_body_state_long_double_t final_state;
    long double flight_time_s;
    long double max_height_m;
    long double max_range_m;
}
bbtc_eb_trajectory_result_long_double_t;

/**
 * @brief Run a complete external-ballistics trajectory at native float.
 *
 * @param input Required trajectory input record.
 * @param samples Caller-owned output buffer; must have room for at least
 *        one sample. If `sample_capacity == 0`, the run performs input
 *        validation and provider binding but does not integrate.
 * @param sample_capacity Number of sample records available in `samples`.
 * @param[out] out_result Required result destination.
 * @return SUCCESS on a completed simulation (any termination except
 *         NOT_RUN and INTEGRATION_FAILED), or the specific startup or
 *         integration error status.
 */
bbtc_status_e
bbtc_eb_trajectory_run_float(
    const bbtc_eb_trajectory_input_float_t* input,
    bbtc_eb_trajectory_sample_float_t* samples,
    size_t sample_capacity,
    bbtc_eb_trajectory_result_float_t* out_result);

/** @brief Native-double counterpart of ::bbtc_eb_trajectory_run_float. */
bbtc_status_e
bbtc_eb_trajectory_run_double(
    const bbtc_eb_trajectory_input_double_t* input,
    bbtc_eb_trajectory_sample_double_t* samples,
    size_t sample_capacity,
    bbtc_eb_trajectory_result_double_t* out_result);

/** @brief Native-long-double counterpart of ::bbtc_eb_trajectory_run_float. */
bbtc_status_e
bbtc_eb_trajectory_run_long_double(
    const bbtc_eb_trajectory_input_long_double_t* input,
    bbtc_eb_trajectory_sample_long_double_t* samples,
    size_t sample_capacity,
    bbtc_eb_trajectory_result_long_double_t* out_result);

#ifdef __cplusplus
    } /* extern "C" */
#endif
#endif /* BBTC_EXTERNAL_BALLISTICS_TRAJECTORY_H */

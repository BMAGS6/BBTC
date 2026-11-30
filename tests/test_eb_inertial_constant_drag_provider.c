/**
 * @file
 * @brief Contract tests for EB2.3 inertial constant-drag provider composition.
 */

#include <bbtc/bbtc.h>

#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>


typedef bbtc_status_e
(*config_validate_float_fn)(
    const bbtc_eb_inertial_constant_drag_provider_config_float_t*
);
typedef bbtc_status_e
(*config_validate_double_fn)(
    const bbtc_eb_inertial_constant_drag_provider_config_double_t*
);
typedef bbtc_status_e
(*config_validate_long_double_fn)(
    const bbtc_eb_inertial_constant_drag_provider_config_long_double_t*
);

typedef bbtc_status_e
(*provider_bind_float_fn)(
    const bbtc_eb_inertial_constant_drag_provider_config_float_t*,
    bbtc_eb_state_derivative_provider_float_t*
);
typedef bbtc_status_e
(*provider_bind_double_fn)(
    const bbtc_eb_inertial_constant_drag_provider_config_double_t*,
    bbtc_eb_state_derivative_provider_double_t*
);
typedef bbtc_status_e
(*provider_bind_long_double_fn)(
    const bbtc_eb_inertial_constant_drag_provider_config_long_double_t*,
    bbtc_eb_state_derivative_provider_long_double_t*
);

static_assert(_Generic(
    &bbtc_eb_inertial_constant_drag_provider_config_validate_float,
    config_validate_float_fn: 1,
    default: 0
));
static_assert(_Generic(
    &bbtc_eb_inertial_constant_drag_provider_config_validate_double,
    config_validate_double_fn: 1,
    default: 0
));
static_assert(_Generic(
    &bbtc_eb_inertial_constant_drag_provider_config_validate_long_double,
    config_validate_long_double_fn: 1,
    default: 0
));
static_assert(_Generic(
    &bbtc_eb_inertial_constant_drag_provider_bind_float,
    provider_bind_float_fn: 1,
    default: 0
));
static_assert(_Generic(
    &bbtc_eb_inertial_constant_drag_provider_bind_double,
    provider_bind_double_fn: 1,
    default: 0
));
static_assert(_Generic(
    &bbtc_eb_inertial_constant_drag_provider_bind_long_double,
    provider_bind_long_double_fn: 1,
    default: 0
));


#define BBTC_EB_ASSERT_CONFIG_TYPES_AND_ORDER(SUFFIX)                       \
    static_assert(_Generic(                                                \
        ((bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t*)0)  \
            ->projectile,                                                  \
        bbtc_eb_projectile_properties_##SUFFIX##_t: 1,                    \
        default: 0                                                         \
    ));                                                                    \
    static_assert(_Generic(                                                \
        ((bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t*)0)  \
            ->constant_force_moment,                                       \
        bbtc_eb_force_moment_##SUFFIX##_t: 1,                             \
        default: 0                                                         \
    ));                                                                    \
    static_assert(_Generic(                                                \
        ((bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t*)0)  \
            ->reference_frame_provider,                                    \
        bbtc_eb_reference_frame_provider_##SUFFIX##_t: 1,                 \
        default: 0                                                         \
    ));                                                                    \
    static_assert(_Generic(                                                \
        ((bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t*)0)  \
            ->environment_provider,                                        \
        bbtc_eb_environment_provider_##SUFFIX##_t: 1,                     \
        default: 0                                                         \
    ));                                                                    \
    static_assert(_Generic(                                                \
        ((bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t*)0)  \
            ->drag_model,                                                  \
        bbtc_eb_constant_drag_model_##SUFFIX##_t: 1,                      \
        default: 0                                                         \
    ));                                                                    \
    static_assert(                                                         \
        offsetof(                                                          \
            bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t,   \
            projectile                                                     \
        ) < offsetof(                                                      \
            bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t,   \
            constant_force_moment                                          \
        )                                                                  \
    );                                                                     \
    static_assert(                                                         \
        offsetof(                                                          \
            bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t,   \
            constant_force_moment                                          \
        ) < offsetof(                                                      \
            bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t,   \
            reference_frame_provider                                       \
        )                                                                  \
    );                                                                     \
    static_assert(                                                         \
        offsetof(                                                          \
            bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t,   \
            reference_frame_provider                                       \
        ) < offsetof(                                                      \
            bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t,   \
            environment_provider                                           \
        )                                                                  \
    );                                                                     \
    static_assert(                                                         \
        offsetof(                                                          \
            bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t,   \
            environment_provider                                           \
        ) < offsetof(                                                      \
            bbtc_eb_inertial_constant_drag_provider_config_##SUFFIX##_t,   \
            drag_model                                                     \
        )                                                                  \
    )

BBTC_EB_ASSERT_CONFIG_TYPES_AND_ORDER(float);
BBTC_EB_ASSERT_CONFIG_TYPES_AND_ORDER(double);
BBTC_EB_ASSERT_CONFIG_TYPES_AND_ORDER(long_double);

#undef BBTC_EB_ASSERT_CONFIG_TYPES_AND_ORDER


static bbtc_status_e
zero_frame_float(
    const void* context,
    const bbtc_eb_vec3_float_t* position,
    float time_s,
    bbtc_eb_reference_frame_sample_float_t* out_sample
)
{
    (void)context;
    (void)position;
    (void)time_s;
    *out_sample = (bbtc_eb_reference_frame_sample_float_t){0};
    return BBTC_STATUS_SUCCESS;
}


static bbtc_status_e
zero_environment_float(
    const void* context,
    const bbtc_eb_vec3_float_t* position,
    float time_s,
    bbtc_eb_environment_sample_float_t* out_sample
)
{
    (void)context;
    (void)position;
    (void)time_s;
    *out_sample = (bbtc_eb_environment_sample_float_t)
    {
        .temperature_k = 1.0f
    };
    return BBTC_STATUS_SUCCESS;
}


static bbtc_status_e
zero_frame_long_double(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position,
    long double time_s,
    bbtc_eb_reference_frame_sample_long_double_t* out_sample
)
{
    (void)context;
    (void)position;
    (void)time_s;
    *out_sample = (bbtc_eb_reference_frame_sample_long_double_t){0};
    return BBTC_STATUS_SUCCESS;
}


static bbtc_status_e
zero_environment_long_double(
    const void* context,
    const bbtc_eb_vec3_long_double_t* position,
    long double time_s,
    bbtc_eb_environment_sample_long_double_t* out_sample
)
{
    (void)context;
    (void)position;
    (void)time_s;
    *out_sample = (bbtc_eb_environment_sample_long_double_t)
    {
        .temperature_k = 1.0L
    };
    return BBTC_STATUS_SUCCESS;
}


typedef struct recorder_double_t
{
    size_t sequence;
    size_t frame_count;
    size_t environment_count;
    size_t frame_order;
    size_t environment_order;
    bbtc_eb_vec3_double_t frame_position;
    bbtc_eb_vec3_double_t environment_position;
    double frame_time_s;
    double environment_time_s;
    bbtc_status_e frame_status;
    bbtc_status_e environment_status;
    bbtc_eb_reference_frame_sample_double_t frame_sample;
    bbtc_eb_environment_sample_double_t environment_sample;
}
recorder_double_t;


static bbtc_status_e
recording_frame_double(
    const void* context,
    const bbtc_eb_vec3_double_t* position,
    double time_s,
    bbtc_eb_reference_frame_sample_double_t* out_sample
)
{
    recorder_double_t* const recorder = (recorder_double_t*)context;

    ++recorder->frame_count;
    recorder->frame_order = ++recorder->sequence;
    recorder->frame_position = *position;
    recorder->frame_time_s = time_s;

    if (recorder->frame_status != BBTC_STATUS_SUCCESS)
        return recorder->frame_status;

    *out_sample = recorder->frame_sample;
    return BBTC_STATUS_SUCCESS;
}


static bbtc_status_e
recording_environment_double(
    const void* context,
    const bbtc_eb_vec3_double_t* position,
    double time_s,
    bbtc_eb_environment_sample_double_t* out_sample
)
{
    recorder_double_t* const recorder = (recorder_double_t*)context;

    ++recorder->environment_count;
    recorder->environment_order = ++recorder->sequence;
    recorder->environment_position = *position;
    recorder->environment_time_s = time_s;

    if (recorder->environment_status != BBTC_STATUS_SUCCESS)
        return recorder->environment_status;

    *out_sample = recorder->environment_sample;
    return BBTC_STATUS_SUCCESS;
}


static bbtc_status_e
poison_derivative_double(
    const void* context,
    const bbtc_eb_rigid_body_state_double_t* state,
    bbtc_eb_rigid_body_state_derivative_double_t* out_derivative
)
{
    (void)context;
    (void)state;
    (void)out_derivative;
    return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
}


static bbtc_eb_projectile_properties_double_t
valid_projectile_double(void)
{
    return (bbtc_eb_projectile_properties_double_t)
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
    };
}


static bbtc_eb_rigid_body_state_double_t
valid_state_double(void)
{
    return (bbtc_eb_rigid_body_state_double_t)
    {
        .orientation_world_from_body = {.w = 1.0},
        .position_m = {.x = 2.0, .y = 4.0, .z = 6.0},
        .velocity_m_per_s = {.x = 3.0, .y = 4.0, .z = 0.0},
        .angular_velocity_body_rad_per_s = {0},
        .time_s = 1.0
    };
}


static recorder_double_t
valid_recorder_double(void)
{
    return (recorder_double_t)
    {
        .frame_status = BBTC_STATUS_SUCCESS,
        .environment_status = BBTC_STATUS_SUCCESS,
        .frame_sample =
        {
            .gravitational_acceleration_reference_m_per_s2 = {.z = -8.0}
        },
        .environment_sample =
        {
            .air_velocity_world_m_per_s = {0},
            .temperature_k = 1.0,
            .absolute_pressure_pa = 0.0,
            .air_density_kg_per_m3 = 2.0,
            .speed_of_sound_m_per_s = 5.0
        }
    };
}


static bbtc_eb_inertial_constant_drag_provider_config_double_t
valid_config_double(recorder_double_t* recorder)
{
    return (bbtc_eb_inertial_constant_drag_provider_config_double_t)
    {
        .projectile = valid_projectile_double(),
        .constant_force_moment =
        {
            .applied_force_reference_n = {.x = 4.0, .y = 2.0},
            .applied_moment_body_n_m = {.x = 6.0}
        },
        .reference_frame_provider =
        {
            .sample = recording_frame_double,
            .context = recorder
        },
        .environment_provider =
        {
            .sample = recording_environment_double,
            .context = recorder
        },
        .drag_model =
        {
            .drag_coefficient = 0.5
        }
    };
}


#define BBTC_EB_SCALAR_POSITIVE_ZERO(VALUE) \
    ((VALUE) == 0 && !signbit(VALUE))

static int
derivative_is_exact_zero_double(
    const bbtc_eb_rigid_body_state_derivative_double_t* derivative
)
{
    return BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->orientation_world_from_body_derivative_per_s.x
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->orientation_world_from_body_derivative_per_s.y
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->orientation_world_from_body_derivative_per_s.z
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->orientation_world_from_body_derivative_per_s.w
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->position_derivative_reference_m_per_s.x
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->position_derivative_reference_m_per_s.y
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->position_derivative_reference_m_per_s.z
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->velocity_derivative_reference_m_per_s2.x
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->velocity_derivative_reference_m_per_s2.y
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->velocity_derivative_reference_m_per_s2.z
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->angular_velocity_derivative_body_rad_per_s2.x
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->angular_velocity_derivative_body_rad_per_s2.y
           )
        && BBTC_EB_SCALAR_POSITIVE_ZERO(
               derivative->angular_velocity_derivative_body_rad_per_s2.z
           );
}

#undef BBTC_EB_SCALAR_POSITIVE_ZERO


static int
test_native_family_smoke(void)
{
    const bbtc_eb_inertial_constant_drag_provider_config_float_t float_config =
    {
        .projectile =
        {
            .principal_inertia =
            {
                .moment_about_x_kg_m2 = 1.0f,
                .moment_about_y_kg_m2 = 1.0f,
                .moment_about_z_kg_m2 = 1.0f
            },
            .mass_kg = 1.0f,
            .reference_diameter_m = 1.0f,
            .reference_area_m2 = 1.0f
        },
        .reference_frame_provider = {.sample = zero_frame_float},
        .environment_provider = {.sample = zero_environment_float},
        .drag_model = {.drag_coefficient = 0.0f}
    };
    const bbtc_eb_rigid_body_state_float_t float_state =
    {
        .orientation_world_from_body = {.w = 1.0f}
    };
    bbtc_eb_state_derivative_provider_float_t float_provider = {0};
    bbtc_eb_rigid_body_state_derivative_float_t float_derivative = {0};

    if (bbtc_eb_inertial_constant_drag_provider_config_validate_float(
            &float_config
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_inertial_constant_drag_provider_bind_float(
            &float_config,
            &float_provider
        ) != BBTC_STATUS_SUCCESS
        || bbtc_eb_state_derivative_provider_evaluate_float(
            &float_provider,
            &float_state,
            &float_derivative
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_inertial_constant_drag_provider_config_long_double_t
        long_double_config =
    {
        .projectile =
        {
            .principal_inertia =
            {
                .moment_about_x_kg_m2 = 1.0L,
                .moment_about_y_kg_m2 = 1.0L,
                .moment_about_z_kg_m2 = 1.0L
            },
            .mass_kg = 1.0L,
            .reference_diameter_m = 1.0L,
            .reference_area_m2 = 1.0L
        },
        .reference_frame_provider = {.sample = zero_frame_long_double},
        .environment_provider = {.sample = zero_environment_long_double},
        .drag_model = {.drag_coefficient = -0.0L}
    };
    const bbtc_eb_rigid_body_state_long_double_t long_double_state =
    {
        .orientation_world_from_body = {.w = 1.0L}
    };
    bbtc_eb_state_derivative_provider_long_double_t long_double_provider = {0};
    bbtc_eb_rigid_body_state_derivative_long_double_t long_double_derivative =
        {0};

    return bbtc_eb_inertial_constant_drag_provider_config_validate_long_double(
               &long_double_config
           ) == BBTC_STATUS_SUCCESS
            && bbtc_eb_inertial_constant_drag_provider_bind_long_double(
                &long_double_config,
                &long_double_provider
            ) == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_long_double(
                &long_double_provider,
                &long_double_state,
                &long_double_derivative
            ) == BBTC_STATUS_SUCCESS
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_config_validation_and_binding(void)
{
    recorder_double_t recorder = valid_recorder_double();
    bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);

    if (bbtc_eb_inertial_constant_drag_provider_config_validate_double(NULL)
        != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_inertial_constant_drag_provider_config_double_t bad = config;
    bad.projectile.mass_kg = 0.0;
    if (bbtc_eb_inertial_constant_drag_provider_config_validate_double(&bad)
        != BBTC_STATUS_OUTSIDE_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    bad = config;
    bad.constant_force_moment.applied_force_reference_n.x = NAN;
    if (bbtc_eb_inertial_constant_drag_provider_config_validate_double(&bad)
        != BBTC_STATUS_NAN_INPUT)
    {
        return EXIT_FAILURE;
    }

    bad = config;
    bad.drag_model.drag_coefficient = -1.0;
    if (bbtc_eb_inertial_constant_drag_provider_config_validate_double(&bad)
        != BBTC_STATUS_OUTSIDE_DOMAIN)
    {
        return EXIT_FAILURE;
    }

    bad = config;
    bad.reference_frame_provider.sample = NULL;
    if (bbtc_eb_inertial_constant_drag_provider_config_validate_double(&bad)
        != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    bad = config;
    bad.environment_provider.sample = NULL;
    if (bbtc_eb_inertial_constant_drag_provider_config_validate_double(&bad)
        != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, NULL)
        != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    bbtc_eb_state_derivative_provider_double_t provider =
    {
        .evaluate = poison_derivative_double,
        .context = &recorder
    };

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(NULL, &provider)
            != BBTC_STATUS_INVALID_ARGUMENT
        || provider.evaluate != NULL
        || provider.context != NULL)
    {
        return EXIT_FAILURE;
    }

    bad = config;
    bad.drag_model.drag_coefficient = -1.0;
    provider.evaluate = poison_derivative_double;
    provider.context = &recorder;

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&bad, &provider)
            != BBTC_STATUS_OUTSIDE_DOMAIN
        || provider.evaluate != NULL
        || provider.context != NULL)
    {
        return EXIT_FAILURE;
    }

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || provider.evaluate == NULL
        || provider.context != &config)
    {
        return EXIT_FAILURE;
    }

    config.drag_model.drag_coefficient = -1.0;

    bbtc_eb_rigid_body_state_double_t state = valid_state_double();
    bbtc_eb_rigid_body_state_derivative_double_t derivative =
    {
        .position_derivative_reference_m_per_s = {.x = 99.0},
        .velocity_derivative_reference_m_per_s2 = {.x = 99.0}
    };

    return bbtc_eb_state_derivative_provider_evaluate_double(
               &provider,
               &state,
               &derivative
           ) == BBTC_STATUS_OUTSIDE_DOMAIN
            && recorder.frame_count == 0
            && recorder.environment_count == 0
            && derivative_is_exact_zero_double(&derivative)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_by_value_storage_and_borrowed_contexts(void)
{
    recorder_double_t first = valid_recorder_double();
    recorder_double_t second = valid_recorder_double();

    bbtc_eb_projectile_properties_double_t projectile =
        valid_projectile_double();
    bbtc_eb_force_moment_double_t force_moment =
    {
        .applied_force_reference_n = {.x = 4.0}
    };
    bbtc_eb_reference_frame_provider_double_t frame_provider =
    {
        .sample = recording_frame_double,
        .context = &first
    };
    bbtc_eb_environment_provider_double_t environment_provider =
    {
        .sample = recording_environment_double,
        .context = &first
    };
    bbtc_eb_constant_drag_model_double_t drag_model =
    {
        .drag_coefficient = 0.5
    };

    const bbtc_eb_inertial_constant_drag_provider_config_double_t config =
    {
        .projectile = projectile,
        .constant_force_moment = force_moment,
        .reference_frame_provider = frame_provider,
        .environment_provider = environment_provider,
        .drag_model = drag_model
    };

    projectile.mass_kg = 99.0;
    force_moment.applied_force_reference_n.x = 99.0;
    frame_provider.sample = NULL;
    frame_provider.context = &second;
    environment_provider.sample = NULL;
    environment_provider.context = &second;
    drag_model.drag_coefficient = 99.0;

    return config.projectile.mass_kg == 2.0
            && config.constant_force_moment.applied_force_reference_n.x == 4.0
            && config.reference_frame_provider.sample == recording_frame_double
            && config.reference_frame_provider.context == &first
            && config.environment_provider.sample == recording_environment_double
            && config.environment_provider.context == &first
            && config.drag_model.drag_coefficient == 0.5
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_nominal_composition_and_sampling(void)
{
    recorder_double_t recorder = valid_recorder_double();
    const bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    const bbtc_eb_rigid_body_state_double_t state = valid_state_double();

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || bbtc_eb_state_derivative_provider_evaluate_double(
            &provider,
            &state,
            &derivative
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return recorder.frame_count == 1
            && recorder.environment_count == 1
            && recorder.frame_order == 1
            && recorder.environment_order == 2
            && recorder.frame_position.x == state.position_m.x
            && recorder.frame_position.y == state.position_m.y
            && recorder.frame_position.z == state.position_m.z
            && recorder.environment_position.x == state.position_m.x
            && recorder.environment_position.y == state.position_m.y
            && recorder.environment_position.z == state.position_m.z
            && recorder.frame_time_s == state.time_s
            && recorder.environment_time_s == state.time_s
            && derivative.position_derivative_reference_m_per_s.x == 3.0
            && derivative.position_derivative_reference_m_per_s.y == 4.0
            && derivative.velocity_derivative_reference_m_per_s2.x == -5.5
            && derivative.velocity_derivative_reference_m_per_s2.y == -9.0
            && derivative.velocity_derivative_reference_m_per_s2.z == -8.0
            && derivative.angular_velocity_derivative_body_rad_per_s2.x == 2.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_moving_air_changes_drag_direction(void)
{
    recorder_double_t recorder = valid_recorder_double();
    recorder.frame_sample = (bbtc_eb_reference_frame_sample_double_t){0};
    recorder.environment_sample.air_velocity_world_m_per_s =
        (bbtc_eb_vec3_double_t){.x = 4.0, .y = 8.0, .z = 0.0};
    recorder.environment_sample.speed_of_sound_m_per_s = 10.0;

    bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    config.constant_force_moment = (bbtc_eb_force_moment_double_t){0};

    bbtc_eb_rigid_body_state_double_t state = valid_state_double();
    state.velocity_m_per_s =
        (bbtc_eb_vec3_double_t){.x = 10.0, .y = 0.0, .z = 0.0};

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    return bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_SUCCESS
            && derivative.velocity_derivative_reference_m_per_s2.x == -30.0
            && derivative.velocity_derivative_reference_m_per_s2.y == 40.0
            && derivative.velocity_derivative_reference_m_per_s2.z == 0.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_zero_coefficient_shortcuts(void)
{
    recorder_double_t recorder = valid_recorder_double();
    recorder.environment_status = BBTC_STATUS_ITERATION_LIMIT;

    bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    config.drag_model.drag_coefficient = 0.0;

    bbtc_eb_inertial_constant_drag_provider_config_double_t invalid = config;
    invalid.environment_provider.sample = NULL;
    if (bbtc_eb_inertial_constant_drag_provider_config_validate_double(
            &invalid
        ) != BBTC_STATUS_INVALID_ARGUMENT)
    {
        return EXIT_FAILURE;
    }

    const bbtc_eb_rigid_body_state_double_t state = valid_state_double();
    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || bbtc_eb_state_derivative_provider_evaluate_double(
            &provider,
            &state,
            &derivative
        ) != BBTC_STATUS_SUCCESS
        || recorder.frame_count != 1
        || recorder.environment_count != 0
        || derivative.velocity_derivative_reference_m_per_s2.x != 2.0
        || derivative.velocity_derivative_reference_m_per_s2.y != 1.0
        || derivative.velocity_derivative_reference_m_per_s2.z != -8.0)
    {
        return EXIT_FAILURE;
    }

    recorder = valid_recorder_double();
    recorder.environment_status = BBTC_STATUS_ITERATION_LIMIT;
    config = valid_config_double(&recorder);
    config.drag_model.drag_coefficient = -0.0;
    provider = (bbtc_eb_state_derivative_provider_double_t){0};

    return bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_SUCCESS
            && recorder.frame_count == 1
            && recorder.environment_count == 0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_zero_density_still_samples_environment(void)
{
    recorder_double_t recorder = valid_recorder_double();
    recorder.environment_sample.air_density_kg_per_m3 = 0.0;
    recorder.environment_sample.speed_of_sound_m_per_s = 0.0;

    const bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    const bbtc_eb_rigid_body_state_double_t state = valid_state_double();

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    return bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_SUCCESS
            && recorder.frame_count == 1
            && recorder.environment_count == 1
            && derivative.velocity_derivative_reference_m_per_s2.x == 2.0
            && derivative.velocity_derivative_reference_m_per_s2.y == 1.0
            && derivative.velocity_derivative_reference_m_per_s2.z == -8.0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_frame_model_precedence(void)
{
    recorder_double_t recorder = valid_recorder_double();
    recorder.frame_sample.reference_frame_angular_velocity_reference_rad_per_s.y =
        1.0;
    recorder.environment_status = BBTC_STATUS_ITERATION_LIMIT;

    bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    config.drag_model.drag_coefficient = 0.0;
    const bbtc_eb_rigid_body_state_double_t state = valid_state_double();

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative =
    {
        .velocity_derivative_reference_m_per_s2 = {.x = 99.0}
    };

    return bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION
            && recorder.frame_count == 1
            && recorder.environment_count == 0
            && derivative_is_exact_zero_double(&derivative)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_provider_failure_propagation(void)
{
    recorder_double_t recorder = valid_recorder_double();
    bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    const bbtc_eb_rigid_body_state_double_t state = valid_state_double();

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    recorder.frame_status = BBTC_STATUS_ITERATION_LIMIT;
    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || bbtc_eb_state_derivative_provider_evaluate_double(
            &provider,
            &state,
            &derivative
        ) != BBTC_STATUS_ITERATION_LIMIT
        || recorder.frame_count != 1
        || recorder.environment_count != 0)
    {
        return EXIT_FAILURE;
    }

    recorder = valid_recorder_double();
    recorder.environment_status = BBTC_STATUS_ITERATION_LIMIT;
    config = valid_config_double(&recorder);
    provider = (bbtc_eb_state_derivative_provider_double_t){0};

    return bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_ITERATION_LIMIT
            && recorder.frame_count == 1
            && recorder.environment_count == 1
            && derivative_is_exact_zero_double(&derivative)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_invalid_provider_outputs(void)
{
    recorder_double_t recorder = valid_recorder_double();
    bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    const bbtc_eb_rigid_body_state_double_t state = valid_state_double();

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    recorder.frame_sample.gravitational_acceleration_reference_m_per_s2.x = NAN;

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || bbtc_eb_state_derivative_provider_evaluate_double(
            &provider,
            &state,
            &derivative
        ) != BBTC_STATUS_NAN_INPUT
        || recorder.environment_count != 0)
    {
        return EXIT_FAILURE;
    }

    recorder = valid_recorder_double();
    recorder.environment_sample.temperature_k = 0.0;
    config = valid_config_double(&recorder);
    provider = (bbtc_eb_state_derivative_provider_double_t){0};

    return bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_OUTSIDE_DOMAIN
            && recorder.frame_count == 1
            && recorder.environment_count == 1
            && derivative_is_exact_zero_double(&derivative)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_eb21_and_eb22_failure_propagation(void)
{
    recorder_double_t recorder = valid_recorder_double();
    bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    bbtc_eb_rigid_body_state_double_t state = valid_state_double();

    recorder.environment_sample.air_velocity_world_m_per_s.x = -DBL_MAX;
    recorder.environment_sample.air_density_kg_per_m3 = 0.0;
    recorder.environment_sample.speed_of_sound_m_per_s = 0.0;
    state.velocity_m_per_s.x = DBL_MAX;

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || bbtc_eb_state_derivative_provider_evaluate_double(
            &provider,
            &state,
            &derivative
        ) != BBTC_STATUS_NUMERICAL_FAILURE
        || !derivative_is_exact_zero_double(&derivative))
    {
        return EXIT_FAILURE;
    }

    recorder = valid_recorder_double();
    recorder.environment_sample.air_density_kg_per_m3 = DBL_MAX;
    recorder.environment_sample.speed_of_sound_m_per_s = 1.0;
    config = valid_config_double(&recorder);
    config.drag_model.drag_coefficient = 2.0;
    state = valid_state_double();
    state.velocity_m_per_s =
        (bbtc_eb_vec3_double_t){.x = 1.0, .y = 0.0, .z = 0.0};
    provider = (bbtc_eb_state_derivative_provider_double_t){0};

    return bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_NUMERICAL_FAILURE
            && derivative_is_exact_zero_double(&derivative)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_composed_force_overflow(void)
{
    recorder_double_t recorder = valid_recorder_double();
    recorder.environment_sample.air_density_kg_per_m3 = DBL_MAX;
    recorder.environment_sample.speed_of_sound_m_per_s = 1.0;

    bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    config.drag_model.drag_coefficient = 1.0;
    config.constant_force_moment.applied_force_reference_n.x = -DBL_MAX;
    config.constant_force_moment.applied_force_reference_n.y = 0.0;

    bbtc_eb_rigid_body_state_double_t state = valid_state_double();
    state.velocity_m_per_s =
        (bbtc_eb_vec3_double_t){.x = 1.0, .y = 0.0, .z = 0.0};

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative =
    {
        .position_derivative_reference_m_per_s = {.x = 99.0}
    };

    return bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
                == BBTC_STATUS_SUCCESS
            && bbtc_eb_state_derivative_provider_evaluate_double(
                &provider,
                &state,
                &derivative
            ) == BBTC_STATUS_NUMERICAL_FAILURE
            && derivative_is_exact_zero_double(&derivative)
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


static int
test_inputs_are_not_mutated(void)
{
    recorder_double_t recorder = valid_recorder_double();
    const bbtc_eb_inertial_constant_drag_provider_config_double_t config =
        valid_config_double(&recorder);
    const bbtc_eb_rigid_body_state_double_t state = valid_state_double();

    const double config_mass = config.projectile.mass_kg;
    const double config_area = config.projectile.reference_area_m2;
    const double config_force_x =
        config.constant_force_moment.applied_force_reference_n.x;
    const double config_moment_x =
        config.constant_force_moment.applied_moment_body_n_m.x;
    const double config_cd = config.drag_model.drag_coefficient;
    const bbtc_eb_reference_frame_provider_double_fn frame_callback =
        config.reference_frame_provider.sample;
    const bbtc_eb_environment_provider_double_fn environment_callback =
        config.environment_provider.sample;

    const bbtc_eb_vec3_double_t state_position = state.position_m;
    const bbtc_eb_vec3_double_t state_velocity = state.velocity_m_per_s;
    const double state_time_s = state.time_s;

    bbtc_eb_state_derivative_provider_double_t provider = {0};
    bbtc_eb_rigid_body_state_derivative_double_t derivative = {0};

    if (bbtc_eb_inertial_constant_drag_provider_bind_double(&config, &provider)
            != BBTC_STATUS_SUCCESS
        || bbtc_eb_state_derivative_provider_evaluate_double(
            &provider,
            &state,
            &derivative
        ) != BBTC_STATUS_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return config.projectile.mass_kg == config_mass
            && config.projectile.reference_area_m2 == config_area
            && config.constant_force_moment.applied_force_reference_n.x
                == config_force_x
            && config.constant_force_moment.applied_moment_body_n_m.x
                == config_moment_x
            && config.drag_model.drag_coefficient == config_cd
            && config.reference_frame_provider.sample == frame_callback
            && config.environment_provider.sample == environment_callback
            && state.position_m.x == state_position.x
            && state.position_m.y == state_position.y
            && state.position_m.z == state_position.z
            && state.velocity_m_per_s.x == state_velocity.x
            && state.velocity_m_per_s.y == state_velocity.y
            && state.velocity_m_per_s.z == state_velocity.z
            && state.time_s == state_time_s
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}


int
main(void)
{
    if (test_native_family_smoke() != EXIT_SUCCESS
        || test_config_validation_and_binding() != EXIT_SUCCESS
        || test_by_value_storage_and_borrowed_contexts() != EXIT_SUCCESS
        || test_nominal_composition_and_sampling() != EXIT_SUCCESS
        || test_moving_air_changes_drag_direction() != EXIT_SUCCESS
        || test_zero_coefficient_shortcuts() != EXIT_SUCCESS
        || test_zero_density_still_samples_environment() != EXIT_SUCCESS
        || test_frame_model_precedence() != EXIT_SUCCESS
        || test_provider_failure_propagation() != EXIT_SUCCESS
        || test_invalid_provider_outputs() != EXIT_SUCCESS
        || test_eb21_and_eb22_failure_propagation() != EXIT_SUCCESS
        || test_composed_force_overflow() != EXIT_SUCCESS
        || test_inputs_are_not_mutated() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

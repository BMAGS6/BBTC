/**
 * @file
 * @brief Native-double EB5.1 environment provider regression suite.
 *
 * This suite covers request validation, fail-closed callbacks, diagnostic
 * precedence, provider ordering, B5 binding, vacuum, and native precision.
 * Named scenarios are separate functions instead of one large test body.
 *
 * The mutable model below is strictly test-only instrumentation; production
 * model contexts remain caller-owned and must respect provider lifetimes.
 */

#include "eb_environment_composition_test_internal.h"

/**
 * @brief Mutable *test-only* callback model for double family.
 *
 * The production API does not allocate, own, or mutate this model. State is
 * used here to count invocations and to inject otherwise hard-to-observe
 * failures. The environment in production should use a stable snapshot.
 */
typedef struct test_context_double_t
{
    unsigned atmosphere_calls;
    unsigned wind_calls;
    unsigned sequence_count;
    unsigned sequence[16];
    bbtc_eb_vec3_double_t expected_position;
    double expected_time;
    bbtc_status_e atmosphere_status;
    bbtc_status_e wind_status;
    bbtc_eb_atmosphere_sample_double_t atmosphere;
    bbtc_eb_vec3_double_t wind;
}
test_context_double_t;

static_assert(offsetof(bbtc_eb_atmosphere_provider_double_t, sample)
              < offsetof(bbtc_eb_atmosphere_provider_double_t, context));
static_assert(offsetof(bbtc_eb_wind_provider_double_t, sample)
              < offsetof(bbtc_eb_wind_provider_double_t, context));
static_assert(offsetof(bbtc_eb_environment_composition_double_t, atmosphere)
              < offsetof(bbtc_eb_environment_composition_double_t, wind));
static_assert(offsetof(bbtc_eb_atmosphere_sample_double_t, temperature_k)
              < offsetof(bbtc_eb_atmosphere_sample_double_t, absolute_pressure_pa));
static_assert(offsetof(bbtc_eb_atmosphere_sample_double_t, absolute_pressure_pa)
              < offsetof(bbtc_eb_atmosphere_sample_double_t, air_density_kg_per_m3));
static_assert(offsetof(bbtc_eb_atmosphere_sample_double_t, air_density_kg_per_m3)
              < offsetof(bbtc_eb_atmosphere_sample_double_t, speed_of_sound_m_per_s));
static_assert(_Generic(((bbtc_eb_atmosphere_sample_double_t*)0)->temperature_k,
                       double: 1, default: 0));
static_assert(_Generic(((bbtc_eb_atmosphere_provider_double_t*)0)->sample,
                       bbtc_eb_atmosphere_provider_double_fn: 1, default: 0));
static_assert(_Generic(((bbtc_eb_wind_provider_double_t*)0)->sample,
                       bbtc_eb_wind_provider_double_fn: 1, default: 0));

/** @brief Inspect named fields rather than padding (which is unspecified). */
static int
is_zero_atmosphere_double(const bbtc_eb_atmosphere_sample_double_t* atmosphere)
{
    return atmosphere->temperature_k == 0
        && atmosphere->absolute_pressure_pa == 0
        && atmosphere->air_density_kg_per_m3 == 0
        && atmosphere->speed_of_sound_m_per_s == 0;
}

static int
is_zero_vec_double(const bbtc_eb_vec3_double_t* v)
{
    return v->x == 0
        && v->y == 0
        && v->z == 0;
}

static int
is_zero_env_double(const bbtc_eb_environment_sample_double_t* e)
{
    return is_zero_vec_double(&e->air_velocity_world_m_per_s)
        && e->temperature_k == 0
        && e->absolute_pressure_pa == 0
        && e->air_density_kg_per_m3 == 0
        && e->speed_of_sound_m_per_s == 0;
}

/** @brief Reset callback counts without rewriting physical sample fixtures. */
static void
reset_counts_double(test_context_double_t* context)
{
    context->atmosphere_calls = 0u;
    context->wind_calls = 0u;
    context->sequence_count = 0u;
}

/**
 * @brief Assert dispatch pre-zeroing and record the atmosphere callback order.
 */
static bbtc_status_e
sample_atmosphere_double(
    const void* context_pointer,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_atmosphere_sample_double_t* out_sample
)
{
    test_context_double_t* context = (test_context_double_t*)context_pointer;
    if (context == NULL || !is_zero_atmosphere_double(out_sample)
        || position_world_m->x != context->expected_position.x
        || position_world_m->y != context->expected_position.y
        || position_world_m->z != context->expected_position.z
        || time_s != context->expected_time
        || context->sequence_count >= 16u)
    {
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
    }

    ++context->atmosphere_calls;
    context->sequence[context->sequence_count++] = 1u;
    *out_sample = context->atmosphere;
    return context->atmosphere_status;
}

/** @brief Assert dispatch pre-zeroing and record the wind callback order. */
static bbtc_status_e
sample_wind_double(
    const void* context_pointer,
    const bbtc_eb_vec3_double_t* position_world_m,
    double time_s,
    bbtc_eb_vec3_double_t* out_sample
)
{
    test_context_double_t* context = (test_context_double_t*)context_pointer;
    if (context == NULL || !is_zero_vec_double(out_sample)
        || position_world_m->x != context->expected_position.x
        || position_world_m->y != context->expected_position.y
        || position_world_m->z != context->expected_position.z
        || time_s != context->expected_time
        || context->sequence_count >= 16u)
    {
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;
    }

    ++context->wind_calls;
    context->sequence[context->sequence_count++] = 2u;
    *out_sample = context->wind;
    return context->wind_status;
}

/** @brief All base values are finite and physically B4-admissible. */
static test_context_double_t
make_context_double(void)
{
    return (test_context_double_t)
    {
        .expected_position = {.x = (double)-12, .y = 31, .z = (double)-7},
        .expected_time = 2,
        .atmosphere_status = BBTC_STATUS_SUCCESS,
        .wind_status = BBTC_STATUS_SUCCESS,
        .atmosphere =
        {
            .temperature_k = 293,
            .absolute_pressure_pa = 95000,
            .air_density_kg_per_m3 = 1.1,
            .speed_of_sound_m_per_s = 339
        },
        .wind = {.x = (double)-6, .y = 2, .z = (double)-1}
    };
}

static bbtc_eb_environment_composition_double_t
make_composition_double(test_context_double_t* context)
{
    return (bbtc_eb_environment_composition_double_t)
    {
        .atmosphere =
        {
            .sample = sample_atmosphere_double,
            .context = context
        },
        .wind = {
            .sample = sample_wind_double,
            .context = context
        }
    };
}

/**
 * @brief Verify *whole-record* precedence and B4-compatible weak closure.
 */
static int
test_sample_validation_double(void)
{
    test_context_double_t context = make_context_double();
    bbtc_eb_atmosphere_sample_double_t atmosphere = context.atmosphere;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            NULL
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );

    atmosphere.absolute_pressure_pa = 0;
    atmosphere.air_density_kg_per_m3 = 0;
    atmosphere.speed_of_sound_m_per_s = 0;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_SUCCESS
    ); /* Exact vacuum. */

    atmosphere.absolute_pressure_pa = 10;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_SUCCESS
    ); /* Permissible noncanonical vacuum. */

    atmosphere = context.atmosphere;
    atmosphere.temperature_k = 0;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );
    atmosphere = context.atmosphere;
    atmosphere.absolute_pressure_pa = (double)-1;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );
    atmosphere = context.atmosphere;
    atmosphere.air_density_kg_per_m3 = (double)-1;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );
    atmosphere = context.atmosphere;
    atmosphere.speed_of_sound_m_per_s = (double)-1;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );
    atmosphere.speed_of_sound_m_per_s = 0;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );

    atmosphere = context.atmosphere;
    atmosphere.temperature_k = INFINITY;
    atmosphere.speed_of_sound_m_per_s = NAN;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_NAN_INPUT
    );
    atmosphere.speed_of_sound_m_per_s = 339;
    REQUIRE(
        bbtc_eb_atmosphere_sample_validate_double(
            &atmosphere
        ) == BBTC_STATUS_NONFINITE_INPUT
    );
    return EXIT_SUCCESS;
}

/**
 * @brief Check standalone dispatch, structural precedence, and zero outputs.
 */
static int
test_independent_dispatch_double(void)
{
    test_context_double_t context = make_context_double();
    const bbtc_eb_vec3_double_t position = context.expected_position;
    const bbtc_eb_atmosphere_provider_double_t atmosphere =
    {
        .sample = sample_atmosphere_double,
        .context = &context
    };
    const bbtc_eb_wind_provider_double_t wind_provider =
    {
        .sample = sample_wind_double,
        .context = &context
    };
    bbtc_eb_atmosphere_sample_double_t atmosphere_result = {0};
    bbtc_eb_vec3_double_t wind_result = {0};

    atmosphere_result = context.atmosphere;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            &position,
            context.expected_time,
            &atmosphere_result
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(atmosphere_result.temperature_k == context.atmosphere.temperature_k);

    wind_result = context.wind;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            &position,
            context.expected_time,
            &wind_result
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(context.wind_calls == 1u);
    REQUIRE(wind_result.x == context.wind.x);
    REQUIRE(wind_result.y == context.wind.y);
    REQUIRE(wind_result.z == context.wind.z);

    reset_counts_double(&context);
    atmosphere_result = context.atmosphere;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            NULL,
            &position,
            context.expected_time,
            &atmosphere_result
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));
    wind_result = context.wind;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            NULL,
            &position,
            context.expected_time,
            &wind_result
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_vec_double(&wind_result));
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            &position,
            context.expected_time,
            NULL
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            &position,
            context.expected_time,
            NULL
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(context.atmosphere_calls == 0u);
    REQUIRE(context.wind_calls == 0u);

    /* Missing callbacks are structural errors even with nonfinite input. */
    const bbtc_eb_atmosphere_provider_double_t no_atmos = {0};
    const bbtc_eb_wind_provider_double_t no_wind = {0};
    atmosphere_result = context.atmosphere;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &no_atmos,
            &position,
            NAN,
            &atmosphere_result
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));
    wind_result = context.wind;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &no_wind,
            &position,
            NAN,
            &wind_result
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_vec_double(&wind_result));

    atmosphere_result = context.atmosphere;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            NULL,
            NAN,
            &atmosphere_result
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));
    wind_result = context.wind;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            NULL,
            NAN,
            &wind_result
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_vec_double(&wind_result));

    bbtc_eb_vec3_double_t bad_position = position;
    bad_position.x = NAN;
    atmosphere_result = context.atmosphere;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            &bad_position,
            INFINITY,
            &atmosphere_result
        ) == BBTC_STATUS_NAN_INPUT
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));
    wind_result = context.wind;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            &bad_position,
            INFINITY,
            &wind_result
        ) == BBTC_STATUS_NAN_INPUT
    );
    REQUIRE(is_zero_vec_double(&wind_result));
    bad_position = position;
    bad_position.z = (double)-INFINITY;
    atmosphere_result = context.atmosphere;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            &bad_position,
            (double)-1,
            &atmosphere_result
        ) == BBTC_STATUS_NONFINITE_INPUT
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));
    wind_result = context.wind;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            &bad_position,
            (double)-1,
            &wind_result
        ) == BBTC_STATUS_NONFINITE_INPUT
    );
    REQUIRE(is_zero_vec_double(&wind_result));
    atmosphere_result = context.atmosphere;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            &position,
            (double)-1,
            &atmosphere_result
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));
    wind_result = context.wind;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            &position,
            (double)-1,
            &wind_result
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );
    REQUIRE(is_zero_vec_double(&wind_result));
    REQUIRE(context.atmosphere_calls == 0u);
    REQUIRE(context.wind_calls == 0u);

    context.atmosphere_status = BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            &position,
            context.expected_time,
            &atmosphere_result
        ) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));
    context.atmosphere_status = BBTC_STATUS_SUCCESS;
    context.atmosphere.speed_of_sound_m_per_s = 0;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            &position,
            context.expected_time,
            &atmosphere_result
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));
    context.atmosphere.speed_of_sound_m_per_s = 339;
    context.atmosphere.absolute_pressure_pa = INFINITY;
    context.atmosphere.speed_of_sound_m_per_s = NAN;
    REQUIRE(
        bbtc_eb_atmosphere_provider_sample_double(
            &atmosphere,
            &position,
            context.expected_time,
            &atmosphere_result
        ) == BBTC_STATUS_NAN_INPUT
    );
    REQUIRE(is_zero_atmosphere_double(&atmosphere_result));

    context.wind_status = BBTC_STATUS_ITERATION_LIMIT;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            &position,
            context.expected_time,
            &wind_result
        ) == BBTC_STATUS_ITERATION_LIMIT
    );
    REQUIRE(is_zero_vec_double(&wind_result));
    context.wind_status = BBTC_STATUS_SUCCESS;
    context.wind.x = INFINITY;
    context.wind.y = NAN;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            &position,
            context.expected_time,
            &wind_result
        ) == BBTC_STATUS_NAN_INPUT
    );
    REQUIRE(is_zero_vec_double(&wind_result));
    context.wind.y = 1;
    REQUIRE(
        bbtc_eb_wind_provider_sample_double(
            &wind_provider,
            &position,
            context.expected_time,
            &wind_result
        ) == BBTC_STATUS_NONFINITE_INPUT
    );
    REQUIRE(is_zero_vec_double(&wind_result));

    return EXIT_SUCCESS;
}

/**
 * @brief Check ordered composition, transactional errors, vacuum and B5 bind.
 */
static int
test_composition_double(void)
{
    test_context_double_t context = make_context_double();
    bbtc_eb_environment_composition_double_t composition = make_composition_double(&context);
    const bbtc_eb_vec3_double_t position = context.expected_position;
    bbtc_eb_environment_sample_double_t environment = {0};
    bbtc_eb_environment_provider_double_t b5_provider = {0};

    REQUIRE(
        bbtc_eb_environment_composition_bind_double(
            &composition,
            &b5_provider
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(b5_provider.sample != NULL && b5_provider.context == &composition);
    REQUIRE(context.atmosphere_calls == 0u);
    REQUIRE(context.wind_calls == 0u);
    environment.temperature_k = 1; /* Deliberately dirty destination. */
    REQUIRE(
        bbtc_eb_environment_provider_sample_double(
            &b5_provider,
            &position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(context.wind_calls == 1u);
    REQUIRE(context.sequence_count == 2u);
    REQUIRE(context.sequence[0] == 1u);
    REQUIRE(context.sequence[1] == 2u);
    REQUIRE(environment.temperature_k == context.atmosphere.temperature_k);
    REQUIRE(environment.absolute_pressure_pa == context.atmosphere.absolute_pressure_pa);
    REQUIRE(environment.air_density_kg_per_m3 == context.atmosphere.air_density_kg_per_m3);
    REQUIRE(environment.speed_of_sound_m_per_s == context.atmosphere.speed_of_sound_m_per_s);
    REQUIRE(environment.air_velocity_world_m_per_s.x == context.wind.x);
    REQUIRE(environment.air_velocity_world_m_per_s.y == context.wind.y);
    REQUIRE(environment.air_velocity_world_m_per_s.z == context.wind.z);

    /* Direct evaluation is equivalent to the same request via B5. */
    reset_counts_double(&context);
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(context.wind_calls == 1u);

    /* A missing wind callback suppresses *both* provider invocations. */
    reset_counts_double(&context);
    composition.wind.sample = NULL;
    environment.temperature_k = 1;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            NAN,
            &environment
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_env_double(&environment));
    REQUIRE(context.atmosphere_calls == 0u);
    REQUIRE(context.wind_calls == 0u);
    b5_provider.sample = NULL;
    b5_provider.context = &context;
    REQUIRE(
        bbtc_eb_environment_composition_bind_double(
            &composition,
            &b5_provider
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(b5_provider.sample == NULL && b5_provider.context == NULL);
    REQUIRE(context.atmosphere_calls == 0u);
    REQUIRE(context.wind_calls == 0u);
    composition.wind.sample = sample_wind_double;

    environment.temperature_k = 1;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            NULL,
            &position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_env_double(&environment));
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            context.expected_time,
            NULL
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    environment.temperature_k = 1;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            NULL,
            NAN,
            &environment
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(is_zero_env_double(&environment));
    REQUIRE(
        bbtc_eb_environment_composition_bind_double(
            &composition,
            NULL
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    b5_provider.sample = NULL;
    b5_provider.context = &context;
    REQUIRE(
        bbtc_eb_environment_composition_bind_double(
            NULL,
            &b5_provider
        ) == BBTC_STATUS_INVALID_ARGUMENT
    );
    REQUIRE(b5_provider.sample == NULL && b5_provider.context == NULL);

    bbtc_eb_vec3_double_t invalid_position = position;
    invalid_position.y = NAN;
    environment.temperature_k = 1;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &invalid_position,
            INFINITY,
            &environment
        ) == BBTC_STATUS_NAN_INPUT
    );
    REQUIRE(is_zero_env_double(&environment));
    invalid_position = position;
    invalid_position.x = (double)-INFINITY;
    environment.temperature_k = 1;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &invalid_position,
            (double)-1,
            &environment
        ) == BBTC_STATUS_NONFINITE_INPUT
    );
    REQUIRE(is_zero_env_double(&environment));
    environment.temperature_k = 1;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            (double)-1,
            &environment
        ) == BBTC_STATUS_OUTSIDE_DOMAIN
    );
    REQUIRE(is_zero_env_double(&environment));
    REQUIRE(context.atmosphere_calls == 0u);
    REQUIRE(context.wind_calls == 0u);

    /* First failure wins: no wind invocation, even if it could succeed. */
    context.atmosphere_status = BBTC_STATUS_ITERATION_LIMIT;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_ITERATION_LIMIT
    );
    REQUIRE(is_zero_env_double(&environment));
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(context.wind_calls == 0u);
    context.atmosphere_status = BBTC_STATUS_SUCCESS;
    context.wind_status = BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
    reset_counts_double(&context);
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION
    );
    REQUIRE(is_zero_env_double(&environment));
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(context.wind_calls == 1u);
    context.wind_status = BBTC_STATUS_SUCCESS;

    /* An explicit model numerical failure is propagated unchanged. */
    reset_counts_double(&context);
    context.atmosphere_status = BBTC_STATUS_NUMERICAL_FAILURE;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_NUMERICAL_FAILURE
    );
    REQUIRE(is_zero_env_double(&environment));
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(context.wind_calls == 0u);
    context.atmosphere_status = BBTC_STATUS_SUCCESS;

    /* Exact vacuum still samples wind, even if its values are nonzero. */
    reset_counts_double(&context);
    context.atmosphere.absolute_pressure_pa = 0;
    context.atmosphere.air_density_kg_per_m3 = 0;
    context.atmosphere.speed_of_sound_m_per_s = 0;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(environment.air_density_kg_per_m3 == 0);
    REQUIRE(environment.air_velocity_world_m_per_s.x == context.wind.x);
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(context.wind_calls == 1u);
    reset_counts_double(&context);
    context.wind_status = BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION;
    REQUIRE(
        bbtc_eb_environment_composition_evaluate_double(
            &composition,
            &position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION
    );
    REQUIRE(is_zero_env_double(&environment));
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(context.wind_calls == 1u);

    return EXIT_SUCCESS;
}

/**
 * @brief Reorder requests deliberately to detect hidden monotonic-time_s state.
 */
/**
 * @brief Confirm model values survive every API layer in native precision.
 *
 * nextafter selects an adjacent representable value in the current family.
 * For platforms where long double is wider than double, this will detect
 * an accidental double conversion in the EB5.1 chain. It remains valid on
 * platforms where both formats have equal precision.
 */
static int
test_native_precision_double(void)
{
    test_context_double_t context = make_context_double();
    bbtc_eb_environment_composition_double_t composition = make_composition_double(&context);
    const double temperature = nextafter(293, 294);
    const double wind_x = nextafter((double)-6, (double)-5);
    context.atmosphere.temperature_k = temperature;
    context.wind.x = wind_x;

    bbtc_eb_environment_provider_double_t b5_provider = {0};
    bbtc_eb_environment_sample_double_t environment = {0};
    REQUIRE(
        bbtc_eb_environment_composition_bind_double(
            &composition,
            &b5_provider
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(
        bbtc_eb_environment_provider_sample_double(
            &b5_provider,
            &context.expected_position,
            context.expected_time,
            &environment
        ) == BBTC_STATUS_SUCCESS
    );
    REQUIRE(environment.temperature_k == temperature);
    REQUIRE(environment.air_velocity_world_m_per_s.x == wind_x);
    REQUIRE(context.atmosphere_calls == 1u);
    REQUIRE(context.wind_calls == 1u);
    return EXIT_SUCCESS;
}

static int
test_out_of_order_double(void)
{
    test_context_double_t context = make_context_double();
    const bbtc_eb_environment_composition_double_t composition =
        make_composition_double(&context);
    bbtc_eb_environment_sample_double_t environment = {0};
    const double times[] = {3, 0, 1};
    for (size_t i = 0; i < sizeof(times) / sizeof(times[0]); ++i)
    {
        context.expected_time = times[i];
        reset_counts_double(&context);
        REQUIRE(
            bbtc_eb_environment_composition_evaluate_double(
                &composition,
                &context.expected_position,
                times[i],
                &environment
            ) == BBTC_STATUS_SUCCESS
        );
        REQUIRE(context.atmosphere_calls == 1u);
        REQUIRE(context.wind_calls == 1u);
        REQUIRE(context.sequence[0] == 1u);
        REQUIRE(context.sequence[1] == 2u);
    }
    return EXIT_SUCCESS;
}

/**
 * @brief Run every native-double EB5.1 regression group.
 *
 * A failing group stops this precision suite and preserves the reporting
 * location from the REQUIRE assertion that observed the failure.
 */
int
bbtc_test_environment_composition_double(void)
{
    if (test_sample_validation_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (test_independent_dispatch_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (test_composition_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (test_out_of_order_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    if (test_native_precision_double() != EXIT_SUCCESS)
    {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

/**
 * @file
 * @brief Local-frame A1 mapping, failure, and EB5.1 composition regression.
 *
 * The direct A1 evaluator remains the authority for its atmosphere law. These
 * checks instead exercise the new coordinate boundary, zero-on-failure, three
 * native types, and the actual borrowed EB5.1 provider/composition path.
 */
#include <bbtc/external_ballistics/ussa76_a1_provider.h>
#include <bbtc/external_ballistics/environment_composition.h>

#include <fenv.h>
#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#define REQUIRE(condition)                  \
    do                                      \
    {                                       \
        if (!(condition))                   \
        {                                   \
            fprintf(stderr, "FAIL:%d\n", __LINE__); \
            return 1;                       \
        }                                   \
    } while (0)

/** @brief Check each failed float callback clears all four fields to +0. */
static bool zero_float(const bbtc_eb_atmosphere_sample_float_t* value)
{
    return value->temperature_k == 0.0f && !signbit(value->temperature_k)
        && value->absolute_pressure_pa == 0.0f && !signbit(value->absolute_pressure_pa)
        && value->air_density_kg_per_m3 == 0.0f && !signbit(value->air_density_kg_per_m3)
        && value->speed_of_sound_m_per_s == 0.0f && !signbit(value->speed_of_sound_m_per_s);
}

/** @brief Compare all float thermodynamic fields, not struct padding. */
static bool equal_float(const bbtc_eb_atmosphere_sample_float_t* a,
                           const bbtc_eb_atmosphere_sample_float_t* b)
{
    return a->temperature_k == b->temperature_k
        && a->absolute_pressure_pa == b->absolute_pressure_pa
        && a->air_density_kg_per_m3 == b->air_density_kg_per_m3
        && a->speed_of_sound_m_per_s == b->speed_of_sound_m_per_s;
}

/** @brief Exercise the native float geometric boundaries and error mapping. */
static int check_float(void)
{
    bbtc_eb_ussa76_a1_float_t model = {0};
    REQUIRE(bbtc_eb_ussa76_a1_init_float(&model) == BBTC_STATUS_SUCCESS);

    bbtc_eb_ussa76_a1_provider_float_t mapping =
    {
        .model = &model,
        .origin_world_m = {5.0f, 7.0f, 11.0f},
        .up_world_unit = {0.0f, 0.0f, 1.0f},
        .origin_geometric_altitude_m = 1'000.0f
    };
    const bbtc_eb_atmosphere_provider_float_t provider =
    {
        .sample = bbtc_eb_ussa76_a1_provider_sample_float,
        .context = &mapping
    };
    bbtc_eb_vec3_float_t position = {5.0f, 7.0f, -989.0f};
    bbtc_eb_atmosphere_sample_float_t mapped = {0};
    bbtc_eb_atmosphere_sample_float_t direct = {0};

    REQUIRE(bbtc_eb_atmosphere_provider_sample_float(&provider, &position,
                0.0f, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(&model, 0.0f, &direct)
            == BBTC_STATUS_SUCCESS && equal_float(&mapped, &direct));

    position.z = 85'011.0f;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_float(&provider, &position,
                2.0f, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(&model, 86'000.0f, &direct)
            == BBTC_STATUS_SUCCESS && equal_float(&mapped, &direct));

    position.z = 11.0f;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_float(&provider, &position,
                1.0f, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_atmosphere_provider_sample_float(&provider, &position,
                0.0f, &direct) == BBTC_STATUS_SUCCESS);
    REQUIRE(equal_float(&mapped, &direct)); /* Time-independent model. */

    position.z = -990.0f;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_float(&provider, &position,
                0.0f, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(zero_float(&mapped));
    position.z = 85'012.0f;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_float(&provider, &position,
                0.0f, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(zero_float(&mapped));

    position.z = NAN;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_float(&provider, &position,
                0.0f, &mapped) == BBTC_STATUS_NAN_INPUT && zero_float(&mapped));
    position.z = 11.0f;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_float(&mapping, &position,
                -1.0f, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN && zero_float(&mapped));
    mapping.up_world_unit.z = 2.0f;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_float(&provider, &position,
                0.0f, &mapped) == BBTC_STATUS_INCONSISTENT_CONFIGURATION);
    REQUIRE(zero_float(&mapped));
    mapping.up_world_unit.z = 1.0f;

    mapping.origin_geometric_altitude_m = NAN;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_float(&mapping, &position,
                0.0f, &mapped) == BBTC_STATUS_NAN_INPUT && zero_float(&mapped));
    mapping.origin_geometric_altitude_m = INFINITY;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_float(&mapping, &position,
                0.0f, &mapped) == BBTC_STATUS_NONFINITE_INPUT && zero_float(&mapped));
    mapping.origin_geometric_altitude_m = 1'000.0f;

    REQUIRE(fesetround(FE_UPWARD) == 0);
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_float(&mapping, &position,
                0.0f, &mapped) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
    REQUIRE(zero_float(&mapped));
    REQUIRE(fesetround(FE_TONEAREST) == 0);

    mapping.origin_world_m.x = -FLT_MAX;
    position.x = FLT_MAX;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_float(&mapping, &position,
                0.0f, &mapped) == BBTC_STATUS_NUMERICAL_FAILURE);
    REQUIRE(zero_float(&mapped));
    mapping.origin_world_m.x = 5.0f;
    position.x = 5.0f;

    mapping.model = NULL;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_float(&mapping, &position,
                0.0f, &mapped) == BBTC_STATUS_INVALID_ARGUMENT && zero_float(&mapped));
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_float(NULL, &position,
                0.0f, &mapped) == BBTC_STATUS_INVALID_ARGUMENT && zero_float(&mapped));
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_float(&mapping, &position,
                0.0f, NULL) == BBTC_STATUS_INVALID_ARGUMENT);
    return 0;
}

/** @brief Check each failed double callback clears all four fields to +0. */
static bool zero_double(const bbtc_eb_atmosphere_sample_double_t* value)
{
    return value->temperature_k == 0.0 && !signbit(value->temperature_k)
        && value->absolute_pressure_pa == 0.0 && !signbit(value->absolute_pressure_pa)
        && value->air_density_kg_per_m3 == 0.0 && !signbit(value->air_density_kg_per_m3)
        && value->speed_of_sound_m_per_s == 0.0 && !signbit(value->speed_of_sound_m_per_s);
}

/** @brief Compare all double thermodynamic fields, not struct padding. */
static bool equal_double(const bbtc_eb_atmosphere_sample_double_t* a,
                           const bbtc_eb_atmosphere_sample_double_t* b)
{
    return a->temperature_k == b->temperature_k
        && a->absolute_pressure_pa == b->absolute_pressure_pa
        && a->air_density_kg_per_m3 == b->air_density_kg_per_m3
        && a->speed_of_sound_m_per_s == b->speed_of_sound_m_per_s;
}

/** @brief Exercise the native double geometric boundaries and error mapping. */
static int check_double(void)
{
    bbtc_eb_ussa76_a1_double_t model = {0};
    REQUIRE(bbtc_eb_ussa76_a1_init_double(&model) == BBTC_STATUS_SUCCESS);

    bbtc_eb_ussa76_a1_provider_double_t mapping =
    {
        .model = &model,
        .origin_world_m = {5.0, 7.0, 11.0},
        .up_world_unit = {0.0, 0.0, 1.0},
        .origin_geometric_altitude_m = 1'000.0
    };
    const bbtc_eb_atmosphere_provider_double_t provider =
    {
        .sample = bbtc_eb_ussa76_a1_provider_sample_double,
        .context = &mapping
    };
    bbtc_eb_vec3_double_t position = {5.0, 7.0, -989.0};
    bbtc_eb_atmosphere_sample_double_t mapped = {0};
    bbtc_eb_atmosphere_sample_double_t direct = {0};

    REQUIRE(bbtc_eb_atmosphere_provider_sample_double(&provider, &position,
                0.0, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(&model, 0.0, &direct)
            == BBTC_STATUS_SUCCESS && equal_double(&mapped, &direct));

    position.z = 85'011.0;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_double(&provider, &position,
                2.0, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(&model, 86'000.0, &direct)
            == BBTC_STATUS_SUCCESS && equal_double(&mapped, &direct));

    position.z = 11.0;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_double(&provider, &position,
                1.0, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_atmosphere_provider_sample_double(&provider, &position,
                0.0, &direct) == BBTC_STATUS_SUCCESS);
    REQUIRE(equal_double(&mapped, &direct)); /* Time-independent model. */

    position.z = -990.0;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_double(&provider, &position,
                0.0, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(zero_double(&mapped));
    position.z = 85'012.0;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_double(&provider, &position,
                0.0, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(zero_double(&mapped));

    position.z = NAN;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_double(&provider, &position,
                0.0, &mapped) == BBTC_STATUS_NAN_INPUT && zero_double(&mapped));
    position.z = 11.0;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_double(&mapping, &position,
                -1.0, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN && zero_double(&mapped));
    mapping.up_world_unit.z = 2.0;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_double(&provider, &position,
                0.0, &mapped) == BBTC_STATUS_INCONSISTENT_CONFIGURATION);
    REQUIRE(zero_double(&mapped));
    mapping.up_world_unit.z = 1.0;

    mapping.origin_geometric_altitude_m = NAN;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_double(&mapping, &position,
                0.0, &mapped) == BBTC_STATUS_NAN_INPUT && zero_double(&mapped));
    mapping.origin_geometric_altitude_m = INFINITY;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_double(&mapping, &position,
                0.0, &mapped) == BBTC_STATUS_NONFINITE_INPUT && zero_double(&mapped));
    mapping.origin_geometric_altitude_m = 1'000.0;

    REQUIRE(fesetround(FE_UPWARD) == 0);
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_double(&mapping, &position,
                0.0, &mapped) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
    REQUIRE(zero_double(&mapped));
    REQUIRE(fesetround(FE_TONEAREST) == 0);

    mapping.origin_world_m.x = -DBL_MAX;
    position.x = DBL_MAX;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_double(&mapping, &position,
                0.0, &mapped) == BBTC_STATUS_NUMERICAL_FAILURE);
    REQUIRE(zero_double(&mapped));
    mapping.origin_world_m.x = 5.0;
    position.x = 5.0;

    mapping.model = NULL;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_double(&mapping, &position,
                0.0, &mapped) == BBTC_STATUS_INVALID_ARGUMENT && zero_double(&mapped));
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_double(NULL, &position,
                0.0, &mapped) == BBTC_STATUS_INVALID_ARGUMENT && zero_double(&mapped));
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_double(&mapping, &position,
                0.0, NULL) == BBTC_STATUS_INVALID_ARGUMENT);
    return 0;
}

/** @brief Check each failed long double callback clears all four fields to +0. */
static bool zero_long_double(const bbtc_eb_atmosphere_sample_long_double_t* value)
{
    return value->temperature_k == 0.0L && !signbit(value->temperature_k)
        && value->absolute_pressure_pa == 0.0L && !signbit(value->absolute_pressure_pa)
        && value->air_density_kg_per_m3 == 0.0L && !signbit(value->air_density_kg_per_m3)
        && value->speed_of_sound_m_per_s == 0.0L && !signbit(value->speed_of_sound_m_per_s);
}

/** @brief Compare all long double thermodynamic fields, not struct padding. */
static bool equal_long_double(const bbtc_eb_atmosphere_sample_long_double_t* a,
                           const bbtc_eb_atmosphere_sample_long_double_t* b)
{
    return a->temperature_k == b->temperature_k
        && a->absolute_pressure_pa == b->absolute_pressure_pa
        && a->air_density_kg_per_m3 == b->air_density_kg_per_m3
        && a->speed_of_sound_m_per_s == b->speed_of_sound_m_per_s;
}

/** @brief Exercise the native long double geometric boundaries and error mapping. */
static int check_long_double(void)
{
    bbtc_eb_ussa76_a1_long_double_t model = {0};
    REQUIRE(bbtc_eb_ussa76_a1_init_long_double(&model) == BBTC_STATUS_SUCCESS);

    bbtc_eb_ussa76_a1_provider_long_double_t mapping =
    {
        .model = &model,
        .origin_world_m = {5.0L, 7.0L, 11.0L},
        .up_world_unit = {0.0L, 0.0L, 1.0L},
        .origin_geometric_altitude_m = 1'000.0L
    };
    const bbtc_eb_atmosphere_provider_long_double_t provider =
    {
        .sample = bbtc_eb_ussa76_a1_provider_sample_long_double,
        .context = &mapping
    };
    bbtc_eb_vec3_long_double_t position = {5.0L, 7.0L, -989.0L};
    bbtc_eb_atmosphere_sample_long_double_t mapped = {0};
    bbtc_eb_atmosphere_sample_long_double_t direct = {0};

    REQUIRE(bbtc_eb_atmosphere_provider_sample_long_double(&provider, &position,
                0.0L, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(&model, 0.0L, &direct)
            == BBTC_STATUS_SUCCESS && equal_long_double(&mapped, &direct));

    position.z = 85'011.0L;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_long_double(&provider, &position,
                2.0L, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(&model, 86'000.0L, &direct)
            == BBTC_STATUS_SUCCESS && equal_long_double(&mapped, &direct));

    position.z = 11.0L;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_long_double(&provider, &position,
                1.0L, &mapped) == BBTC_STATUS_SUCCESS);
    REQUIRE(bbtc_eb_atmosphere_provider_sample_long_double(&provider, &position,
                0.0L, &direct) == BBTC_STATUS_SUCCESS);
    REQUIRE(equal_long_double(&mapped, &direct)); /* Time-independent model. */

    position.z = -990.0L;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_long_double(&provider, &position,
                0.0L, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(zero_long_double(&mapped));
    position.z = 85'012.0L;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_long_double(&provider, &position,
                0.0L, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN);
    REQUIRE(zero_long_double(&mapped));

    position.z = NAN;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_long_double(&provider, &position,
                0.0L, &mapped) == BBTC_STATUS_NAN_INPUT && zero_long_double(&mapped));
    position.z = 11.0L;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_long_double(&mapping, &position,
                -1.0L, &mapped) == BBTC_STATUS_OUTSIDE_DOMAIN && zero_long_double(&mapped));
    mapping.up_world_unit.z = 2.0L;
    REQUIRE(bbtc_eb_atmosphere_provider_sample_long_double(&provider, &position,
                0.0L, &mapped) == BBTC_STATUS_INCONSISTENT_CONFIGURATION);
    REQUIRE(zero_long_double(&mapped));
    mapping.up_world_unit.z = 1.0L;

    mapping.origin_geometric_altitude_m = NAN;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_long_double(&mapping, &position,
                0.0L, &mapped) == BBTC_STATUS_NAN_INPUT && zero_long_double(&mapped));
    mapping.origin_geometric_altitude_m = INFINITY;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_long_double(&mapping, &position,
                0.0L, &mapped) == BBTC_STATUS_NONFINITE_INPUT && zero_long_double(&mapped));
    mapping.origin_geometric_altitude_m = 1'000.0L;

    REQUIRE(fesetround(FE_UPWARD) == 0);
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_long_double(&mapping, &position,
                0.0L, &mapped) == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
    REQUIRE(zero_long_double(&mapped));
    REQUIRE(fesetround(FE_TONEAREST) == 0);

    mapping.origin_world_m.x = -LDBL_MAX;
    position.x = LDBL_MAX;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_long_double(&mapping, &position,
                0.0L, &mapped) == BBTC_STATUS_NUMERICAL_FAILURE);
    REQUIRE(zero_long_double(&mapped));
    mapping.origin_world_m.x = 5.0L;
    position.x = 5.0L;

    mapping.model = NULL;
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_long_double(&mapping, &position,
                0.0L, &mapped) == BBTC_STATUS_INVALID_ARGUMENT && zero_long_double(&mapped));
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_long_double(NULL, &position,
                0.0L, &mapped) == BBTC_STATUS_INVALID_ARGUMENT && zero_long_double(&mapped));
    REQUIRE(bbtc_eb_ussa76_a1_provider_sample_long_double(&mapping, &position,
                0.0L, NULL) == BBTC_STATUS_INVALID_ARGUMENT);
    return 0;
}

/** @brief Deliberate, caller-owned calm wind; count actual dispatches. */
static bbtc_status_e sample_calm_wind(const void* context,
                                     const bbtc_eb_vec3_double_t* position_world_m,
                                     double time_s,
                                     bbtc_eb_vec3_double_t* out_velocity)
{
    (void)position_world_m;
    (void)time_s;
    unsigned* count = (unsigned*)context;
    ++*count;
    *out_velocity = (bbtc_eb_vec3_double_t){0.0, 0.0, 0.0};
    return BBTC_STATUS_SUCCESS;
}

/** @brief Traverse atmosphere -> wind -> sealed B5 provider, in that order. */
static int check_composition(void)
{
    bbtc_eb_ussa76_a1_double_t model = {0};
    REQUIRE(bbtc_eb_ussa76_a1_init_double(&model) == BBTC_STATUS_SUCCESS);
    bbtc_eb_ussa76_a1_provider_double_t mapping =
    {
        .model = &model,
        .origin_world_m = {10.0, 20.0, 30.0},
        .up_world_unit = {0.0, 1.0, 0.0},
        .origin_geometric_altitude_m = 1'000.0
    };
    unsigned wind_calls = 0u;
    const bbtc_eb_environment_composition_double_t composition =
    {
        .atmosphere = {bbtc_eb_ussa76_a1_provider_sample_double, &mapping},
        .wind = {sample_calm_wind, &wind_calls}
    };
    bbtc_eb_environment_provider_double_t environment_provider = {0};
    REQUIRE(bbtc_eb_environment_composition_bind_double(&composition, &environment_provider)
            == BBTC_STATUS_SUCCESS);

    const bbtc_eb_vec3_double_t position = {10.0, 1'020.0, 30.0};
    bbtc_eb_environment_sample_double_t environment = {0};
    bbtc_eb_atmosphere_sample_double_t direct = {0};
    REQUIRE(bbtc_eb_environment_provider_sample_double(&environment_provider, &position,
                0.0, &environment) == BBTC_STATUS_SUCCESS);
    REQUIRE(wind_calls == 1u);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(&model, 2'000.0, &direct)
            == BBTC_STATUS_SUCCESS);
    REQUIRE(environment.temperature_k == direct.temperature_k);
    REQUIRE(environment.absolute_pressure_pa == direct.absolute_pressure_pa);
    REQUIRE(environment.air_density_kg_per_m3 == direct.air_density_kg_per_m3);
    REQUIRE(environment.speed_of_sound_m_per_s == direct.speed_of_sound_m_per_s);
    REQUIRE(environment.air_velocity_world_m_per_s.x == 0.0);

    mapping.up_world_unit.y = 2.0;
    REQUIRE(bbtc_eb_environment_provider_sample_double(&environment_provider, &position,
                0.0, &environment) == BBTC_STATUS_INCONSISTENT_CONFIGURATION);
    REQUIRE(wind_calls == 1u); /* No wind callback after atmosphere failure. */
    REQUIRE(environment.temperature_k == 0.0 && !signbit(environment.temperature_k));
    REQUIRE(environment.absolute_pressure_pa == 0.0 && !signbit(environment.absolute_pressure_pa));
    REQUIRE(environment.air_density_kg_per_m3 == 0.0 && !signbit(environment.air_density_kg_per_m3));
    REQUIRE(environment.speed_of_sound_m_per_s == 0.0 && !signbit(environment.speed_of_sound_m_per_s));
    REQUIRE(environment.air_velocity_world_m_per_s.x == 0.0
            && !signbit(environment.air_velocity_world_m_per_s.x));
    return 0;
}

int main(void)
{
    if (check_float() || check_double() || check_long_double() || check_composition())
        return 1;

    puts("PASS: all three A1 mapping families and EB5.1 composition");
    return 0;
}

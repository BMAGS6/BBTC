/**
 * @file
 * @brief A1 failure precedence and concurrent immutable-context regression.
 */
#include <bbtc/external_ballistics/ussa76_a1.h>

#include <stdatomic.h>
#include <stdbool.h>
#include <fenv.h>
#include <math.h>
#include <stdio.h>
#include <threads.h>

#define REQUIRE(condition)   \
    do                       \
    {                        \
        if (!(condition))    \
            return __LINE__; \
    } while (0)

static const int rejected_modes[3] = {FE_UPWARD, FE_DOWNWARD, FE_TOWARDZERO};

static bool zero_float(const bbtc_eb_atmosphere_sample_float_t* value)
{
    return value->temperature_k == 0.0f && !signbit(value->temperature_k)
        && value->absolute_pressure_pa == 0.0f && !signbit(value->absolute_pressure_pa)
        && value->air_density_kg_per_m3 == 0.0f && !signbit(value->air_density_kg_per_m3)
        && value->speed_of_sound_m_per_s == 0.0f && !signbit(value->speed_of_sound_m_per_s);
}

static bool zero_double(const bbtc_eb_atmosphere_sample_double_t* value)
{
    return value->temperature_k == 0.0 && !signbit(value->temperature_k)
        && value->absolute_pressure_pa == 0.0 && !signbit(value->absolute_pressure_pa)
        && value->air_density_kg_per_m3 == 0.0 && !signbit(value->air_density_kg_per_m3)
        && value->speed_of_sound_m_per_s == 0.0 && !signbit(value->speed_of_sound_m_per_s);
}

static bool zero_long_double(const bbtc_eb_atmosphere_sample_long_double_t* value)
{
    return value->temperature_k == 0.0L && !signbit(value->temperature_k)
        && value->absolute_pressure_pa == 0.0L && !signbit(value->absolute_pressure_pa)
        && value->air_density_kg_per_m3 == 0.0L && !signbit(value->air_density_kg_per_m3)
        && value->speed_of_sound_m_per_s == 0.0L && !signbit(value->speed_of_sound_m_per_s);
}

static int check_float(bbtc_eb_ussa76_a1_float_t* context)
{
    bbtc_eb_atmosphere_sample_float_t sample = {-1.0f, -1.0f, -1.0f, -1.0f};
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(NULL, NAN, &sample)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(zero_float(&sample));
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(context, NAN, NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(context, NAN, &sample)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(zero_float(&sample));
    REQUIRE(bbtc_eb_ussa76_a1_init_float(context) == BBTC_STATUS_SUCCESS);

    for (unsigned mode = 0u; mode < 3u; ++mode)
    {
        REQUIRE(fesetround(rejected_modes[mode]) == 0);
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(context, NAN, &sample)
                == BBTC_STATUS_NAN_INPUT && zero_float(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(context, INFINITY, &sample)
                == BBTC_STATUS_NONFINITE_INPUT && zero_float(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(context, -1.0f, &sample)
                == BBTC_STATUS_OUTSIDE_DOMAIN && zero_float(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_float(context, 1.0f, &sample)
                == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION && zero_float(&sample));

        bbtc_eb_ussa76_a1_float_t rejected = *context;
        REQUIRE(bbtc_eb_ussa76_a1_init_float(&rejected)
                == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
        REQUIRE(rejected.ready == 0u);
        for (unsigned i = 0u; i < 6u; ++i)
            REQUIRE(rejected.layer_cutoff_geometric_m[i] == 0.0f
                    && !signbit(rejected.layer_cutoff_geometric_m[i]));
    }
    REQUIRE(fesetround(FE_TONEAREST) == 0);
    return 0;
}

static int check_double(bbtc_eb_ussa76_a1_double_t* context)
{
    bbtc_eb_atmosphere_sample_double_t sample = {-1.0, -1.0, -1.0, -1.0};
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(NULL, NAN, &sample)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(zero_double(&sample));
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(context, NAN, NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(context, NAN, &sample)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(zero_double(&sample));
    REQUIRE(bbtc_eb_ussa76_a1_init_double(context) == BBTC_STATUS_SUCCESS);

    for (unsigned mode = 0u; mode < 3u; ++mode)
    {
        REQUIRE(fesetround(rejected_modes[mode]) == 0);
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(context, NAN, &sample)
                == BBTC_STATUS_NAN_INPUT && zero_double(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(context, INFINITY, &sample)
                == BBTC_STATUS_NONFINITE_INPUT && zero_double(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(context, -1.0, &sample)
                == BBTC_STATUS_OUTSIDE_DOMAIN && zero_double(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_double(context, 1.0, &sample)
                == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION && zero_double(&sample));

        bbtc_eb_ussa76_a1_double_t rejected = *context;
        REQUIRE(bbtc_eb_ussa76_a1_init_double(&rejected)
                == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
        REQUIRE(rejected.ready == 0u);
        for (unsigned i = 0u; i < 6u; ++i)
            REQUIRE(rejected.layer_cutoff_geometric_m[i] == 0.0
                    && !signbit(rejected.layer_cutoff_geometric_m[i]));
    }
    REQUIRE(fesetround(FE_TONEAREST) == 0);
    return 0;
}

static int check_long_double(bbtc_eb_ussa76_a1_long_double_t* context)
{
    bbtc_eb_atmosphere_sample_long_double_t sample = {-1.0L, -1.0L, -1.0L, -1.0L};
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(NULL, NAN, &sample)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(zero_long_double(&sample));
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(context, NAN, NULL)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(context, NAN, &sample)
            == BBTC_STATUS_INVALID_ARGUMENT);
    REQUIRE(zero_long_double(&sample));
    REQUIRE(bbtc_eb_ussa76_a1_init_long_double(context) == BBTC_STATUS_SUCCESS);

    for (unsigned mode = 0u; mode < 3u; ++mode)
    {
        REQUIRE(fesetround(rejected_modes[mode]) == 0);
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(context, NAN, &sample)
                == BBTC_STATUS_NAN_INPUT && zero_long_double(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(context, INFINITY, &sample)
                == BBTC_STATUS_NONFINITE_INPUT && zero_long_double(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(context, -1.0L, &sample)
                == BBTC_STATUS_OUTSIDE_DOMAIN && zero_long_double(&sample));
        REQUIRE(bbtc_eb_ussa76_a1_evaluate_long_double(context, 1.0L, &sample)
                == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION && zero_long_double(&sample));

        bbtc_eb_ussa76_a1_long_double_t rejected = *context;
        REQUIRE(bbtc_eb_ussa76_a1_init_long_double(&rejected)
                == BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION);
        REQUIRE(rejected.ready == 0u);
        for (unsigned i = 0u; i < 6u; ++i)
            REQUIRE(rejected.layer_cutoff_geometric_m[i] == 0.0L
                    && !signbit(rejected.layer_cutoff_geometric_m[i]));
    }
    REQUIRE(fesetround(FE_TONEAREST) == 0);
    return 0;
}

typedef struct fixture_t
{
    atomic_bool start;
    const bbtc_eb_ussa76_a1_float_t* context_float;
    const bbtc_eb_ussa76_a1_double_t* context_double;
    const bbtc_eb_ussa76_a1_long_double_t* context_long_double;
    bbtc_eb_atmosphere_sample_float_t float_expected[4];
    bbtc_eb_atmosphere_sample_double_t double_expected[4];
    bbtc_eb_atmosphere_sample_long_double_t long_double_expected[4];
} fixture_t;

static const float altitude_float[4] = {0.0f, 10'000.0f, 80'000.0f, 86'000.0f};
static const double altitude_double[4] = {0.0, 10'000.0, 80'000.0, 86'000.0};
static const long double altitude_long_double[4] =
{
    0.0L, 10'000.0L, 80'000.0L, 86'000.0L
};

static bool equal_float(const bbtc_eb_atmosphere_sample_float_t* a,
                        const bbtc_eb_atmosphere_sample_float_t* b)
{
    return a->temperature_k == b->temperature_k
        && a->absolute_pressure_pa == b->absolute_pressure_pa
        && a->air_density_kg_per_m3 == b->air_density_kg_per_m3
        && a->speed_of_sound_m_per_s == b->speed_of_sound_m_per_s;
}

static bool equal_double(const bbtc_eb_atmosphere_sample_double_t* a,
                         const bbtc_eb_atmosphere_sample_double_t* b)
{
    return a->temperature_k == b->temperature_k
        && a->absolute_pressure_pa == b->absolute_pressure_pa
        && a->air_density_kg_per_m3 == b->air_density_kg_per_m3
        && a->speed_of_sound_m_per_s == b->speed_of_sound_m_per_s;
}

static bool equal_long_double(const bbtc_eb_atmosphere_sample_long_double_t* a,
                              const bbtc_eb_atmosphere_sample_long_double_t* b)
{
    return a->temperature_k == b->temperature_k
        && a->absolute_pressure_pa == b->absolute_pressure_pa
        && a->air_density_kg_per_m3 == b->air_density_kg_per_m3
        && a->speed_of_sound_m_per_s == b->speed_of_sound_m_per_s;
}

static int sample_worker(void* argument)
{
    fixture_t* fixture = argument;
    while (!atomic_load_explicit(&fixture->start, memory_order_acquire))
        thrd_yield();
    if (fegetround() != FE_TONEAREST)
        return 1;

    for (unsigned i = 0u; i < 2'048u; ++i)
    {
        const unsigned index = i % 4u;
        bbtc_eb_atmosphere_sample_float_t sample_float = {0};
        bbtc_eb_atmosphere_sample_double_t sample_double = {0};
        bbtc_eb_atmosphere_sample_long_double_t sample_long_double = {0};

        if (bbtc_eb_ussa76_a1_evaluate_float(fixture->context_float,
                                              altitude_float[index], &sample_float)
                != BBTC_STATUS_SUCCESS
            || !equal_float(&sample_float, &fixture->float_expected[index]))
            return 2;
        if (bbtc_eb_ussa76_a1_evaluate_double(fixture->context_double,
                                               altitude_double[index], &sample_double)
                != BBTC_STATUS_SUCCESS
            || !equal_double(&sample_double, &fixture->double_expected[index]))
            return 3;
        if (bbtc_eb_ussa76_a1_evaluate_long_double(fixture->context_long_double,
                                                    altitude_long_double[index],
                                                    &sample_long_double)
                != BBTC_STATUS_SUCCESS
            || !equal_long_double(&sample_long_double, &fixture->long_double_expected[index]))
            return 4;
    }
    return fegetround() == FE_TONEAREST ? 0 : 5;
}

int main(void)
{
    if (fegetround() != FE_TONEAREST)
        return 1;

    bbtc_eb_ussa76_a1_float_t context_float = {0};
    bbtc_eb_ussa76_a1_double_t context_double = {0};
    bbtc_eb_ussa76_a1_long_double_t context_long_double = {0};
    int failed = check_float(&context_float);
    if (failed == 0)
        failed = check_double(&context_double);
    if (failed == 0)
        failed = check_long_double(&context_long_double);
    if (failed != 0)
    {
        fprintf(stderr, "A1 status contract failed at line %d\n", failed);
        return 1;
    }

    fixture_t fixture =
    {
        .context_float = &context_float,
        .context_double = &context_double,
        .context_long_double = &context_long_double
    };
    atomic_init(&fixture.start, false);
    for (unsigned i = 0u; i < 4u; ++i)
    {
        if (bbtc_eb_ussa76_a1_evaluate_float(&context_float, altitude_float[i],
                                             &fixture.float_expected[i]) != BBTC_STATUS_SUCCESS
            || bbtc_eb_ussa76_a1_evaluate_double(&context_double, altitude_double[i],
                                                 &fixture.double_expected[i]) != BBTC_STATUS_SUCCESS
            || bbtc_eb_ussa76_a1_evaluate_long_double(&context_long_double,
                                                      altitude_long_double[i],
                                                      &fixture.long_double_expected[i])
                != BBTC_STATUS_SUCCESS)
        {
            fputs("A1 reference sample failed\n", stderr);
            return 1;
        }
    }

    thrd_t threads[4];
    unsigned started = 0u;
    for (; started < 4u; ++started)
        if (thrd_create(&threads[started], sample_worker, &fixture) != thrd_success)
            break;
    atomic_store_explicit(&fixture.start, true, memory_order_release);

    failed = started == 4u ? 0 : 1;
    for (unsigned i = 0u; i < started; ++i)
    {
        int result = 0;
        if (thrd_join(threads[i], &result) != thrd_success || result != 0)
        {
            fprintf(stderr, "A1 reader thread %u failed, result %d\n", i, result);
            failed = 1;
        }
    }
    if (failed != 0)
        return 1;
    puts("PASS: A1 invalid-input precedence, zero-on-failure, per-call fenv rejection");
    puts("PASS: four concurrent read-only threads, 2'048 samples each per native family");
    return 0;
}

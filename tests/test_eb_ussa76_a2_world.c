/**
 * @file
 * @brief EB5.2 A2-P4b world-coordinate A1/A2 dispatch regression tests.
 *
 * @details Tests the projection as a pure adapter by comparing its tagged
 * output with direct A2-P4a evaluation. A1/A2 atmospheric laws are separately
 * source-tested; this test proves spatial mapping, boundary ownership,
 * availability-mask propagation, native precision, error precedence and
 * zero-on-failure behavior. All reference data use designated initializers
 * or explicit field assignments, independent of structure member order.
 */
#include <bbtc/external_ballistics/ussa76_world.h>

#include <fenv.h>
#include <float.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static int fail(const char* family, unsigned check)
{
    fprintf(stderr, "FAIL: USSA76 world %s check %u\n", family, check);
    return (int)check;
}

#define DEFINE_WORLD_TEST(FAMILY, TYPE, CONTEXT, MAPPING, VECTOR, SAMPLE,              \
                          INIT, WORLD, DIRECT, NEXTAFTER, MAX_VALUE)                    \
static int empty_##FAMILY(const SAMPLE* result) \
{ \
    if (result->region != BBTC_EB_USSA76_REGION_NONE \
        || result->lower.temperature_k != (TYPE)0 \
        || signbit(result->lower.temperature_k) \
        || result->lower.absolute_pressure_pa != (TYPE)0 \
        || signbit(result->lower.absolute_pressure_pa) \
        || result->lower.air_density_kg_per_m3 != (TYPE)0 \
        || signbit(result->lower.air_density_kg_per_m3) \
        || result->lower.speed_of_sound_m_per_s != (TYPE)0 \
        || signbit(result->lower.speed_of_sound_m_per_s) \
        || result->upper.kinetic_temperature_k != (TYPE)0 \
        || signbit(result->upper.kinetic_temperature_k) \
        || result->upper.total_number_density_per_m3 != (TYPE)0 \
        || signbit(result->upper.total_number_density_per_m3) \
        || result->upper.total_mass_density_kg_per_m3 != (TYPE)0 \
        || signbit(result->upper.total_mass_density_kg_per_m3) \
        || result->upper.available_species_mask != 0u) \
        return 0; \
    for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i) \
        if (result->upper.number_density_per_m3[i] != (TYPE)0 \
            || signbit(result->upper.number_density_per_m3[i])) \
            return 0; \
    return 1; \
} \
 \
static int check_##FAMILY(void) \
{ \
    CONTEXT a1 = {0}; \
    if (INIT(&a1) != BBTC_STATUS_SUCCESS) \
        return fail(#FAMILY, 1); \
 \
    MAPPING mapping = \
    { \
        .lower_context = &a1, \
        .origin_world_m = { .x = (TYPE)1000, .y = (TYPE)2000, .z = (TYPE)-500 }, \
        .up_world_unit = { .x = (TYPE)0, .y = (TYPE)1, .z = (TYPE)0 }, \
        .origin_geometric_altitude_m = (TYPE)85'000 \
    }; \
    VECTOR position = mapping.origin_world_m; \
    SAMPLE sample = {0}; \
    SAMPLE expected = {0}; \
 \
    if (WORLD(&mapping, &position, (TYPE)0, NULL) != BBTC_STATUS_INVALID_ARGUMENT) \
        return fail(#FAMILY, 2); \
    if (WORLD(NULL, &position, (TYPE)0, &sample) != BBTC_STATUS_INVALID_ARGUMENT \
        || !empty_##FAMILY(&sample) \
        || WORLD(&mapping, NULL, (TYPE)0, &sample) != BBTC_STATUS_INVALID_ARGUMENT \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 3); \
 \
    /* Offset from the reference position is projected on the supplied Y-up. */ \
    if (WORLD(&mapping, &position, (TYPE)3, &sample) != BBTC_STATUS_SUCCESS \
        || sample.region != BBTC_EB_USSA76_REGION_LOWER \
        || DIRECT(&a1, (TYPE)85'000, &expected) != BBTC_STATUS_SUCCESS \
        || sample.lower.temperature_k != expected.lower.temperature_k \
        || sample.lower.air_density_kg_per_m3 != expected.lower.air_density_kg_per_m3) \
        return fail(#FAMILY, 4); \
 \
    position.y = (TYPE)3000; \
    if (WORLD(&mapping, &position, (TYPE)3, &sample) != BBTC_STATUS_SUCCESS \
        || sample.region != BBTC_EB_USSA76_REGION_LOWER \
        || DIRECT(&a1, (TYPE)86'000, &expected) != BBTC_STATUS_SUCCESS \
        || sample.lower.temperature_k != expected.lower.temperature_k) \
        return fail(#FAMILY, 5); \
 \
    /* First representable altitude ABOVE 86 km is always the A2 side. */ \
    mapping.origin_geometric_altitude_m = (TYPE)86'000; \
    position = mapping.origin_world_m; \
    /* Use a zero projection so the first successor of 86 km survives \
     * independent of the very different ULP at the world origin. */ \
    mapping.origin_geometric_altitude_m = NEXTAFTER((TYPE)86'000, (TYPE)INFINITY); \
    position = mapping.origin_world_m; \
    mapping.lower_context = NULL; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_SUCCESS \
        || sample.region != BBTC_EB_USSA76_REGION_UPPER \
        || DIRECT(NULL, mapping.origin_geometric_altitude_m, &expected) \
               != BBTC_STATUS_SUCCESS \
        || sample.upper.kinetic_temperature_k != expected.upper.kinetic_temperature_k \
        || sample.upper.available_species_mask != UINT32_C(0x1f)) \
        return fail(#FAMILY, 6); \
    for (size_t i = 0u; i < BBTC_EB_USSA76_A2_SPECIES_COUNT; ++i) \
        if (sample.upper.number_density_per_m3[i] != expected.upper.number_density_per_m3[i]) \
            return fail(#FAMILY, 7); \
 \
    /* A2 is context-free, even if the mapping's A1 pointer is null. */ \
    mapping.origin_geometric_altitude_m = (TYPE)150'000; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_SUCCESS \
        || sample.region != BBTC_EB_USSA76_REGION_UPPER \
        || sample.upper.available_species_mask != UINT32_C(0x3f) \
        || sample.lower.temperature_k != (TYPE)0) \
        return fail(#FAMILY, 8); \
 \
    /* The hydrogen domain has a native-representable discontinuity in mask. */ \
    mapping.origin_geometric_altitude_m = NEXTAFTER((TYPE)150'000, (TYPE)-INFINITY); \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_SUCCESS \
        || sample.upper.available_species_mask != UINT32_C(0x1f)) \
        return fail(#FAMILY, 9); \
 \
    /* A lower query with no A1 context must fail, clearing previous A2 data. */ \
    mapping.origin_geometric_altitude_m = (TYPE)85'000; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_INVALID_ARGUMENT \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 10); \
    mapping.lower_context = &a1; \
 \
    /* Up is caller-defined, not hardcoded Y. Test a translated X-up frame. */ \
    mapping.up_world_unit = (VECTOR){ .x = (TYPE)1, .y = (TYPE)0, .z = (TYPE)0 }; \
    mapping.origin_geometric_altitude_m = (TYPE)120'000; \
    position = mapping.origin_world_m; \
    position.x += (TYPE)30'000; \
    mapping.lower_context = NULL; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_SUCCESS \
        || sample.region != BBTC_EB_USSA76_REGION_UPPER \
        || sample.upper.available_species_mask != UINT32_C(0x3f)) \
        return fail(#FAMILY, 11); \
 \
    /* Request validation precedes mapping validation: NaN, +/-inf, time < 0. */ \
    position.y = (TYPE)NAN; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_NAN_INPUT \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 12); \
    position.y = (TYPE)INFINITY; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_NONFINITE_INPUT \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 13); \
    position.y = mapping.origin_world_m.y; \
    if (WORLD(&mapping, &position, (TYPE)-1, &sample) != BBTC_STATUS_OUTSIDE_DOMAIN \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 14); \
    if (WORLD(&mapping, &position, (TYPE)NAN, &sample) != BBTC_STATUS_NAN_INPUT \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 15); \
 \
    /* Mapping validation scans all NaN before any infinity. */ \
    mapping.origin_world_m.y = (TYPE)INFINITY; \
    mapping.up_world_unit.z = (TYPE)NAN; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_NAN_INPUT \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 16); \
    mapping.up_world_unit.z = (TYPE)0; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_NONFINITE_INPUT \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 17); \
    mapping.origin_world_m.y = (TYPE)2000; \
 \
    /* Reject scaled up directions rather than normalizing silently. */ \
    mapping.up_world_unit.x = (TYPE)2; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) \
            != BBTC_STATUS_INCONSISTENT_CONFIGURATION \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 18); \
    mapping.up_world_unit.x = (TYPE)1; \
 \
    /* Valid finite coordinates may still overflow in subtraction. */ \
    position.x = (TYPE)MAX_VALUE; \
    mapping.origin_world_m.x = -(TYPE)MAX_VALUE; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_NUMERICAL_FAILURE \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 19); \
    mapping.origin_world_m.x = (TYPE)1000; \
    position.x = (TYPE)1030'000; \
    mapping.origin_geometric_altitude_m = (TYPE)0; \
 \
    /* Finite mapped position outside [0, 1e6] is a *model* domain error. */ \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_OUTSIDE_DOMAIN \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 20); \
 \
    position.x = (TYPE)1000; \
    mapping.origin_geometric_altitude_m = (TYPE)120'000; \
    if (fesetround(FE_UPWARD) != 0) \
        return fail(#FAMILY, 21); \
    const bbtc_status_e fenv_status = WORLD(&mapping, &position, (TYPE)0, &sample); \
    const int restored = fesetround(FE_TONEAREST); \
    if (restored != 0 || fenv_status != BBTC_STATUS_UNSUPPORTED_MODEL_OR_OPTION \
        || !empty_##FAMILY(&sample)) \
        return fail(#FAMILY, 22); \
 \
    /* End-of-domain samples must also succeed using the reference point. */ \
    mapping.origin_geometric_altitude_m = (TYPE)1'000'000; \
    if (WORLD(&mapping, &position, (TYPE)0, &sample) != BBTC_STATUS_SUCCESS \
        || sample.region != BBTC_EB_USSA76_REGION_UPPER \
        || !(sample.upper.total_number_density_per_m3 > (TYPE)0)) \
        return fail(#FAMILY, 23); \
    return 0; \
}

DEFINE_WORLD_TEST(float, float, bbtc_eb_ussa76_a1_float_t,
                  bbtc_eb_ussa76_world_float_t, bbtc_eb_vec3_float_t,
                  bbtc_eb_ussa76_dispatch_sample_float_t,
                  bbtc_eb_ussa76_a1_init_float, bbtc_eb_ussa76_world_evaluate_float,
                  bbtc_eb_ussa76_dispatch_float, nextafterf, FLT_MAX)
DEFINE_WORLD_TEST(double, double, bbtc_eb_ussa76_a1_double_t,
                  bbtc_eb_ussa76_world_double_t, bbtc_eb_vec3_double_t,
                  bbtc_eb_ussa76_dispatch_sample_double_t,
                  bbtc_eb_ussa76_a1_init_double, bbtc_eb_ussa76_world_evaluate_double,
                  bbtc_eb_ussa76_dispatch_double, nextafter, DBL_MAX)
DEFINE_WORLD_TEST(long_double, long double, bbtc_eb_ussa76_a1_long_double_t,
                  bbtc_eb_ussa76_world_long_double_t, bbtc_eb_vec3_long_double_t,
                  bbtc_eb_ussa76_dispatch_sample_long_double_t,
                  bbtc_eb_ussa76_a1_init_long_double,
                  bbtc_eb_ussa76_world_evaluate_long_double,
                  bbtc_eb_ussa76_dispatch_long_double, nextafterl, LDBL_MAX)
#undef DEFINE_WORLD_TEST

int main(void)
{
    if (fegetround() != FE_TONEAREST)
        return EXIT_FAILURE;

    if (check_float() || check_double() || check_long_double())
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}

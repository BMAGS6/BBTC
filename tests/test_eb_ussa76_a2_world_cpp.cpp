/**
 * @file
 * @brief C++20 consumer smoke test for the opt-in A2-P4b world adapter.
 *
 * @details Verifies the installed C-facing header's layout and linkage can
 * be consumed from C++ without assuming any C++ implementation of the model.
 * The null A1-context rule is preserved for upper-atmosphere queries.
 */
#include <bbtc/external_ballistics/ussa76_world.h>

#include <type_traits>

static_assert(std::is_standard_layout<bbtc_eb_ussa76_world_double_t>::value);
static_assert(std::is_standard_layout<bbtc_eb_ussa76_dispatch_sample_double_t>::value);

int main()
{
    bbtc_eb_ussa76_world_double_t mapping = {};
    mapping.lower_context = nullptr;
    mapping.origin_world_m = {100.0, -50.0, 5.0};
    mapping.up_world_unit = {0.0, 0.0, 1.0};
    mapping.origin_geometric_altitude_m = 120'000.0;

    bbtc_eb_vec3_double_t query = {100.0, -50.0, 5.0};
    bbtc_eb_ussa76_dispatch_sample_double_t result = {};

    if (bbtc_eb_ussa76_world_evaluate_double(&mapping, &query, 10.0, &result)
            != BBTC_STATUS_SUCCESS
        || result.region != BBTC_EB_USSA76_REGION_UPPER
        || result.upper.kinetic_temperature_k != 360.0
        || result.lower.temperature_k != 0.0)
        return 1;

    mapping.origin_geometric_altitude_m = 86'000.0;
    if (bbtc_eb_ussa76_world_evaluate_double(&mapping, &query, 10.0, &result)
            != BBTC_STATUS_INVALID_ARGUMENT
        || result.region != BBTC_EB_USSA76_REGION_NONE)
        return 2;

    bbtc_eb_ussa76_a1_double_t a1 = {};
    if (bbtc_eb_ussa76_a1_init_double(&a1) != BBTC_STATUS_SUCCESS)
        return 3;
    mapping.lower_context = &a1;
    if (bbtc_eb_ussa76_world_evaluate_double(&mapping, &query, 10.0, &result)
            != BBTC_STATUS_SUCCESS
        || result.region != BBTC_EB_USSA76_REGION_LOWER
        || !(result.lower.air_density_kg_per_m3 > 0.0))
        return 4;

    return 0;
}

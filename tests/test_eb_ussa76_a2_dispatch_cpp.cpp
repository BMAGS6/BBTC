/**
 * @file
 * @brief C++20 consumer smoke test for the opt-in C23 USSA76 dispatcher ABI.
 *
 * @details The header provides native C linkage; the C++ consumer does not
 * reinterpret structures or reproduce atmospheric equations. A2 can be
 * sampled with a null A1 context, but A1 requires a correctly initialized
 * context. We also assert tag numeric values to make accidental changes
 * visible before this candidate is promoted to a stable interface.
 */
#include <bbtc/external_ballistics/ussa76_dispatch.h>

#include <type_traits>

static_assert(BBTC_EB_USSA76_REGION_NONE == 0);
static_assert(BBTC_EB_USSA76_REGION_LOWER == 1);
static_assert(BBTC_EB_USSA76_REGION_UPPER == 2);
static_assert(std::is_standard_layout<bbtc_eb_ussa76_dispatch_sample_double_t>::value);

int main()
{
    bbtc_eb_ussa76_dispatch_sample_double_t sample = {};

    if (bbtc_eb_ussa76_dispatch_double(nullptr, 120'000.0, &sample)
            != BBTC_STATUS_SUCCESS
        || sample.region != BBTC_EB_USSA76_REGION_UPPER
        || sample.upper.kinetic_temperature_k != 360.0
        || sample.lower.temperature_k != 0.0)
    {
        return 1;
    }

    if (bbtc_eb_ussa76_dispatch_double(nullptr, 0.0, &sample)
            != BBTC_STATUS_INVALID_ARGUMENT
        || sample.region != BBTC_EB_USSA76_REGION_NONE)
    {
        return 2;
    }

    bbtc_eb_ussa76_a1_double_t context = {};
    if (bbtc_eb_ussa76_a1_init_double(&context) != BBTC_STATUS_SUCCESS)
        return 3;

    if (bbtc_eb_ussa76_dispatch_double(&context, 86'000.0, &sample)
            != BBTC_STATUS_SUCCESS
        || sample.region != BBTC_EB_USSA76_REGION_LOWER
        || !(sample.lower.temperature_k > 0.0)
        || sample.upper.available_species_mask != 0u)
    {
        return 4;
    }

    return 0;
}

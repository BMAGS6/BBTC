/**
 * @file
 * @brief Verify that the opt-in provider's public C23 interface is usable by C++.
 *
 * C++ callers build the same borrowed descriptors and call the C-linkage
 * callback through the sealed EB5.1 dispatcher; no C++ wrapper or conversion
 * through double is needed for the three native families.
 */
#include <bbtc/external_ballistics/ussa76_a1_provider.h>

int main()
{
    bbtc_eb_ussa76_a1_double_t model{};
    if (bbtc_eb_ussa76_a1_init_double(&model) != BBTC_STATUS_SUCCESS)
        return 1;

    const bbtc_eb_ussa76_a1_provider_double_t mapping
    {
        &model,
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 1.0},
        0.0
    };
    const bbtc_eb_atmosphere_provider_double_t provider
    {
        bbtc_eb_ussa76_a1_provider_sample_double,
        &mapping
    };
    const bbtc_eb_vec3_double_t position{0.0, 0.0, 1'000.0};
    bbtc_eb_atmosphere_sample_double_t sample{};

    if (bbtc_eb_atmosphere_provider_sample_double(&provider, &position, 0.0, &sample)
        != BBTC_STATUS_SUCCESS)
    {
        return 2;
    }

    return sample.temperature_k > 0.0 && sample.absolute_pressure_pa > 0.0 ? 0 : 3;
}

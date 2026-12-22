/**
 * @file
 * @brief C++11 consumer smoke test for the opt-in public A2-P3 header.
 *
 * @details Confirms the header keeps C linkage and integer mask constants,
 * and that client code can link the actual C23 BBTC implementation without
 * importing private A2 species or temperature implementation headers.
 */
#include <bbtc/external_ballistics/ussa76_a2.h>

#include <cstdint>

static_assert(BBTC_EB_USSA76_A2_SPECIES_COUNT == 6u, "six upper neutral species");
static_assert(BBTC_EB_USSA76_A2_H == 5u, "atomic H occupies slot five");

int main()
{
    bbtc_eb_ussa76_a2_sample_double_t sample = {};
    const bbtc_status_e status = bbtc_eb_ussa76_a2_evaluate_double(150000.0, &sample);
    if (status != BBTC_STATUS_SUCCESS)
        return 1;
    if (sample.available_species_mask != UINT32_C(0x3f))
        return 2;
    if (!(sample.kinetic_temperature_k > 0.0)
        || !(sample.total_number_density_per_m3 > 0.0)
        || !(sample.total_mass_density_kg_per_m3 > 0.0)
        || !(sample.number_density_per_m3[BBTC_EB_USSA76_A2_H] > 0.0))
    {
        return 3;
    }
    return 0;
}

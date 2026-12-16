/**
 * @file
 * @brief C++11 independent-consumer smoke test for the EB5.1 C ABI.
 *
 * This fixture intentionally uses only the public umbrella header. It proves
 * that a C++ consumer can provide C-linkage-compatible callbacks, build a
 * borrowed two-provider composition, bind to the unchanged B5 interface,
 * and call the C implementation without a host/game adapter.
 */

#include <bbtc/bbtc.h>

#include <cstddef>
#include <type_traits>

static_assert(
    std::is_same<
        decltype(&bbtc_eb_environment_composition_evaluate_double),
        bbtc_status_e (*)(
            const bbtc_eb_environment_composition_double_t*,
            const bbtc_eb_vec3_double_t*,
            double,
            bbtc_eb_environment_sample_double_t*
        )
    >::value,
    "EB5.1 double evaluation must expose the accepted C ABI"
);
static_assert(
    std::is_same<
        decltype(&bbtc_eb_environment_composition_bind_double),
        bbtc_status_e (*)(
            const bbtc_eb_environment_composition_double_t*,
            bbtc_eb_environment_provider_double_t*
        )
    >::value,
    "EB5.1 double binding must expose the accepted C ABI"
);

/** @brief One complete thermodynamic state from a C++ host callback. */
static bbtc_status_e
cpp_atmosphere(
    const void* context,
    const bbtc_eb_vec3_double_t* position,
    double time_s,
    bbtc_eb_atmosphere_sample_double_t* output
)
{
    if (context != nullptr || position == nullptr || time_s != 0.25)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    *output = bbtc_eb_atmosphere_sample_double_t
    {
        290.0, 100000.0, 1.2, 343.0
    };
    return BBTC_STATUS_SUCCESS;
}

/** @brief One velocity in the caller's active reference axes, in m/s. */
static bbtc_status_e
cpp_wind(
    const void* context,
    const bbtc_eb_vec3_double_t* position,
    double time_s,
    bbtc_eb_vec3_double_t* output
)
{
    if (context != nullptr || position == nullptr || time_s != 0.25)
        return BBTC_STATUS_INTERNAL_INVARIANT_FAILURE;

    *output = bbtc_eb_vec3_double_t{-4.0, 1.0, 2.0};
    return BBTC_STATUS_SUCCESS;
}

int
main()
{
    const bbtc_eb_environment_composition_double_t composition =
    {
        {cpp_atmosphere, nullptr},
        {cpp_wind, nullptr}
    };

    bbtc_eb_environment_provider_double_t provider = {};
    if (bbtc_eb_environment_composition_bind_double(&composition, &provider)
            != BBTC_STATUS_SUCCESS
        || provider.context != &composition)
    {
        return 1;
    }

    const bbtc_eb_vec3_double_t position = {-10.0, 20.0, 30.0};
    bbtc_eb_environment_sample_double_t environment = {};
    if (bbtc_eb_environment_provider_sample_double(
            &provider, &position, 0.25, &environment
        ) != BBTC_STATUS_SUCCESS)
    {
        return 1;
    }

    return environment.temperature_k == 290.0
        && environment.absolute_pressure_pa == 100000.0
        && environment.air_density_kg_per_m3 == 1.2
        && environment.speed_of_sound_m_per_s == 343.0
        && environment.air_velocity_world_m_per_s.x == -4.0
        && environment.air_velocity_world_m_per_s.y == 1.0
        && environment.air_velocity_world_m_per_s.z == 2.0
        ? 0 : 1;
}

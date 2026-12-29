/**
 * @file test_eb_reference_drag_provider_cpp.cpp
 * @brief Drag-1b4 C++11 consumer verifying provider C linkage.
 *
 * Verifies the public bind and form-factor signatures and exercises real
 * linkage against the C library.
 */
#include <bbtc/external_ballistics/reference_drag_provider.h>

#include <type_traits>
#include <cstdlib>

using bind_double_t = bbtc_status_e (*)(
    const bbtc_eb_reference_drag_provider_config_double_t*,
    bbtc_eb_aerodynamic_coefficient_provider_double_t*
);

using form_factor_double_t = bbtc_status_e (*)(
    double,
    double,
    double*
);

static_assert(
    std::is_same<
        decltype(&bbtc_eb_reference_drag_provider_bind_double),
        bind_double_t
    >::value,
    "Drag-1b4 bind_double signature changed"
);

static_assert(
    std::is_same<
        decltype(&bbtc_eb_reference_drag_form_factor_double),
        form_factor_double_t
    >::value,
    "Drag-1b4 form_factor_double signature changed"
);

int main()
{
    bbtc_eb_reference_drag_provider_config_double_t cfg;
    cfg.model = BBTC_EB_REFERENCE_DRAG_G7;
    cfg.form_factor = 1.0;

    bbtc_eb_aerodynamic_coefficient_provider_double_t provider = {};
    if (bbtc_eb_reference_drag_provider_bind_double(&cfg, &provider)
            != BBTC_STATUS_SUCCESS)
        return EXIT_FAILURE;

    bbtc_eb_aerodynamic_angles_double_t angles = { 0.0, 0.0 };
    bbtc_eb_aerodynamic_coefficient_result_double_t result = {};

    if (provider.evaluate(provider.context, 2.5, &angles, &result)
            != BBTC_STATUS_SUCCESS)
        return EXIT_FAILURE;

    if (result.coefficients.force_x_coefficient >= 0.0)
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}

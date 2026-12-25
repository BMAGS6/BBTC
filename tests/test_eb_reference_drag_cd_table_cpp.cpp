/**
 * @file
 * @brief Drag-1b3b C++11 consumer verifying exported Cd(Mach) C linkage.
 *
 * The production implementation remains ISO C23. This translation unit
 * deliberately verifies the public header and calls into the linked C library
 * without wrappers or header-only alternative implementations.
 */
#include <bbtc/external_ballistics/reference_drag_cd_table.h>

#include <type_traits>
#include <cstdlib>

/** @brief Detect an inadvertent change in the public native-double signature. */
using evaluator_double_t = bbtc_status_e (*)(
    bbtc_eb_reference_drag_quantity_e,
    const bbtc_eb_reference_drag_node_double_t*,
    size_t,
    double,
    double*
);

static_assert(
    std::is_same<
        decltype(&bbtc_eb_reference_drag_cd_table_evaluate_double),
        evaluator_double_t
    >::value,
    "Drag-1b3b native-double Cd adapter signature changed"
);

/** @brief Exercise a symbol provided by the C library at C++11 link time. */
int main()
{
    const bbtc_eb_reference_drag_node_double_t nodes[] =
    {
        {0.0, 0.25},
        {1.0, 0.50}
    };

    double result = 99.0;
    const bbtc_status_e status =
        bbtc_eb_reference_drag_cd_table_evaluate_double(
            BBTC_EB_REFERENCE_DRAG_QUANTITY_CD,
            nodes,
            2,
            0.5,
            &result
        );

    return status == BBTC_STATUS_SUCCESS && result == 0.375
        ? EXIT_SUCCESS : EXIT_FAILURE;
}

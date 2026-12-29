/**
 * @file test_eb_reference_drag_builtin_cpp.cpp
 * @brief Drag-1b3c C++11 consumer verifying built-in API C linkage.
 *
 * The production implementation remains ISO C23. This translation unit
 * verifies the public header and calls into the linked C library without
 * wrappers or header-only alternatives.
 */
#include <bbtc/external_ballistics/reference_drag_builtin.h>

#include <type_traits>
#include <cstdlib>

using view_double_t = bbtc_status_e (*)(
    bbtc_eb_reference_drag_model_e,
    const bbtc_eb_reference_drag_node_double_t**,
    size_t*
);

using evaluate_double_t = bbtc_status_e (*)(
    bbtc_eb_reference_drag_model_e,
    double,
    double*
);

static_assert(
    std::is_same<
        decltype(&bbtc_eb_reference_drag_builtin_view_double),
        view_double_t
    >::value,
    "Drag-1b3c builtin view signature changed"
);

static_assert(
    std::is_same<
        decltype(&bbtc_eb_reference_drag_builtin_evaluate_double),
        evaluate_double_t
    >::value,
    "Drag-1b3c builtin evaluate signature changed"
);

int main()
{
    const bbtc_eb_reference_drag_node_double_t* nodes = nullptr;
    size_t count = 0;
    bbtc_status_e status = bbtc_eb_reference_drag_builtin_view_double(
        BBTC_EB_REFERENCE_DRAG_G1, &nodes, &count);
    if (status != BBTC_STATUS_SUCCESS || nodes == nullptr || count < 2)
        return EXIT_FAILURE;

    double cd = 0.0;
    status = bbtc_eb_reference_drag_builtin_evaluate_double(
        BBTC_EB_REFERENCE_DRAG_G1, 1.0, &cd);
    if (status != BBTC_STATUS_SUCCESS || cd <= 0.0)
        return EXIT_FAILURE;

    return EXIT_SUCCESS;
}

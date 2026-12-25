/**
 * @file
 * @brief C++11 header/linkage smoke test for the C23 linear-table API.
 *
 * This is a consumer integration check, not a C++ implementation of the
 * interpolator. It verifies real linkage against the C library and the
 * type-specific signatures visible to an independent C++ translation unit.
 */

#include <bbtc/numerics/linear_table.h>

#include <cstddef>
#include <type_traits>

using evaluate_double_fn = bbtc_status_e (*)(
    const bbtc_numeric_linear_node_double_t*, std::size_t, double, double*
);

static_assert(
    std::is_same<decltype(&bbtc_numeric_linear_table_evaluate_double),
                 evaluate_double_fn>::value,
    "public C++11 consumer must see an unmangled double evaluator signature"
);

int main()
{
    const bbtc_numeric_linear_node_double_t nodes[] =
    {
        {-1.0, -4.0},
        {1.0, 4.0}
    };

    double result = -99.0;
    const bbtc_status_e status = bbtc_numeric_linear_table_evaluate_double(
        nodes, 2, 0.0, &result
    );

    return status == BBTC_STATUS_SUCCESS && result == 0.0 ? 0 : 1;
}

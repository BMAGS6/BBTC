/**
 * @file
 * @brief Native-float direct A1/A2 geometric-altitude dispatcher.
 *
 * @details The concrete context, both evaluators, and result type are all
 * native precision. Included shared code performs no cross-type conversions.
 */
#define A2D_SUFFIX float
#define A2D_TYPE float
#define A2D_CONTEXT bbtc_eb_ussa76_a1_float_t
#define A2D_SAMPLE bbtc_eb_ussa76_dispatch_sample_float_t
#define A2D_LOWER_EVALUATE bbtc_eb_ussa76_a1_evaluate_float
#define A2D_UPPER_EVALUATE bbtc_eb_ussa76_a2_evaluate_float
#define A2D_LIT(x) x##f
#include "ussa76_dispatch_family_impl.h"

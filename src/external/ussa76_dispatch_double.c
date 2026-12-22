/**
 * @file
 * @brief Native-double direct A1/A2 geometric-altitude dispatcher.
 *
 * @details The concrete context, both evaluators, and result type are all
 * native precision. Included shared code performs no cross-type conversions.
 */
#define A2D_SUFFIX double
#define A2D_TYPE double
#define A2D_CONTEXT bbtc_eb_ussa76_a1_double_t
#define A2D_SAMPLE bbtc_eb_ussa76_dispatch_sample_double_t
#define A2D_LOWER_EVALUATE bbtc_eb_ussa76_a1_evaluate_double
#define A2D_UPPER_EVALUATE bbtc_eb_ussa76_a2_evaluate_double
#define A2D_LIT(x) x
#include "ussa76_dispatch_family_impl.h"

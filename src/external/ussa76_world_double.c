/**
 * @file
 * @brief Double-family world-space USSA76 dispatcher adapter.
 * @details All mapping arithmetic and dispatch selection use native double.
 */
#include <float.h>

#define A2W_SUFFIX double
#define A2W_TYPE double
#define A2W_MAPPING bbtc_eb_ussa76_world_double_t
#define A2W_VECTOR bbtc_eb_vec3_double_t
#define A2W_SAMPLE bbtc_eb_ussa76_dispatch_sample_double_t
#define A2W_ABS fabs
#define A2W_EPSILON DBL_EPSILON
#define A2W_LIT(x) x
#define A2W_VALIDATE_REQUEST bbtc_eb_environment_request_validate_double
#define A2W_DISPATCH bbtc_eb_ussa76_dispatch_double
#include "ussa76_world_family_impl.h"

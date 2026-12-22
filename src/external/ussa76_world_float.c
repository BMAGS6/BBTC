/**
 * @file
 * @brief Float-family world-space USSA76 dispatcher adapter.
 * @details All mapping arithmetic and dispatch selection use native float.
 */
#include <float.h>

#define A2W_SUFFIX float
#define A2W_TYPE float
#define A2W_MAPPING bbtc_eb_ussa76_world_float_t
#define A2W_VECTOR bbtc_eb_vec3_float_t
#define A2W_SAMPLE bbtc_eb_ussa76_dispatch_sample_float_t
#define A2W_ABS fabsf
#define A2W_EPSILON FLT_EPSILON
#define A2W_LIT(x) x##f
#define A2W_VALIDATE_REQUEST bbtc_eb_environment_request_validate_float
#define A2W_DISPATCH bbtc_eb_ussa76_dispatch_float
#include "ussa76_world_family_impl.h"

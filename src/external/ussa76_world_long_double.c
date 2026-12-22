/**
 * @file
 * @brief Long-double-family world-space USSA76 dispatcher adapter.
 * @details No cast through double is used for any mapping intermediate.
 */
#include <float.h>

#define A2W_SUFFIX long_double
#define A2W_TYPE long double
#define A2W_MAPPING bbtc_eb_ussa76_world_long_double_t
#define A2W_VECTOR bbtc_eb_vec3_long_double_t
#define A2W_SAMPLE bbtc_eb_ussa76_dispatch_sample_long_double_t
#define A2W_ABS fabsl
#define A2W_EPSILON LDBL_EPSILON
#define A2W_LIT(x) x##L
#define A2W_VALIDATE_REQUEST bbtc_eb_environment_request_validate_long_double
#define A2W_DISPATCH bbtc_eb_ussa76_dispatch_long_double
#include "ussa76_world_family_impl.h"

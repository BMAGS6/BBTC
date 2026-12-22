/** @file @brief Native-float USSA76 direct A1 implementation. */
#define A1_SUFFIX float
#define A1_TYPE float
#define A1_CONTEXT bbtc_eb_ussa76_a1_float_t
#define A1_SAMPLE bbtc_eb_atmosphere_sample_float_t
#define A1_MANTISSA_BITS FLT_MANT_DIG
#define A1_EXPECTED_BITS 24
#define A1_EXPECTED_SIZE 4
#define A1_READY_MAGIC UINT32_C(0xA1'76'F0'01)
#define A1_FREXP frexpf
#define A1_NEXTAFTER nextafterf
#define A1_FMA fmaf
#define A1_EXP expf
#define A1_LOG1P log1pf
#define A1_SQRT sqrtf
#define A1_LIT(x) x##f
#include "ussa76_a1_family_impl.h"

/** @file @brief Native-double USSA76 direct A1 implementation. */
#define A1_SUFFIX double
#define A1_TYPE double
#define A1_CONTEXT bbtc_eb_ussa76_a1_double_t
#define A1_SAMPLE bbtc_eb_atmosphere_sample_double_t
#define A1_MANTISSA_BITS DBL_MANT_DIG
#define A1_EXPECTED_BITS 53
#define A1_EXPECTED_SIZE 8
#define A1_READY_MAGIC UINT32_C(0xA1'76'D0'02)
#define A1_FREXP frexp
#define A1_NEXTAFTER nextafter
#define A1_FMA fma
#define A1_EXP exp
#define A1_LOG1P log1p
#define A1_SQRT sqrt
#define A1_LIT(x) x
#include "ussa76_a1_family_impl.h"

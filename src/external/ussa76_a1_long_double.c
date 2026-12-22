/** @file @brief Native-x87-long-double USSA76 direct A1 implementation. */
#define A1_SUFFIX long_double
#define A1_TYPE long double
#define A1_CONTEXT bbtc_eb_ussa76_a1_long_double_t
#define A1_SAMPLE bbtc_eb_atmosphere_sample_long_double_t
#define A1_MANTISSA_BITS LDBL_MANT_DIG
#define A1_EXPECTED_BITS 64
#define A1_EXPECTED_SIZE 16
#define A1_READY_MAGIC UINT32_C(0xA1'76'E0'03)
#define A1_FREXP frexpl
#define A1_NEXTAFTER nextafterl
#define A1_FMA fmal
#define A1_EXP expl
#define A1_LOG1P log1pl
#define A1_SQRT sqrtl
#define A1_LIT(x) x##L
#include "ussa76_a1_family_impl.h"

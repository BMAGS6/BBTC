/** @file @brief Native-double USSA76 A2-P1 temperature-only implementation. */
#include <float.h>
#define A2_TYPE double
#define A2_SUFFIX double
#define A2_LIT(x) x
#define A2_SQRT sqrt
#define A2_EXP exp
#define A2_MANTISSA_BITS DBL_MANT_DIG
#define A2_EXPECTED_BITS 53
#define A2_EXPECTED_SIZE 8
#include "ussa76_a2_temperature_family_impl.h"

/** @file @brief Native-float USSA76 A2-P1 temperature-only implementation. */
#include <float.h>
#define A2_TYPE float
#define A2_SUFFIX float
#define A2_LIT(x) x##f
#define A2_SQRT sqrtf
#define A2_EXP expf
#define A2_MANTISSA_BITS FLT_MANT_DIG
#define A2_EXPECTED_BITS 24
#define A2_EXPECTED_SIZE 4
#include "ussa76_a2_temperature_family_impl.h"

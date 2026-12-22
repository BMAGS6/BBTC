/** @file @brief Native-long-double USSA76 A2-P1 temperature-only implementation. */
#include <float.h>
#define A2_TYPE long double
#define A2_SUFFIX long_double
#define A2_LIT(x) x##L
#define A2_SQRT sqrtl
#define A2_EXP expl
#define A2_MANTISSA_BITS LDBL_MANT_DIG
#define A2_EXPECTED_BITS 64
#define A2_EXPECTED_SIZE 16
#include "ussa76_a2_temperature_family_impl.h"
